#!/usr/bin/env bash
# Everything after Docker is installed. Run on the LAPTOP from the repo root:
#   cd ~/drona_ws/src/drona_swarm && bash scripts/bootstrap.sh          # build the dev image locally (15-30 min)
#   cd ~/drona_ws/src/drona_swarm && bash scripts/bootstrap.sh --pull   # pull the team's prebuilt image from GHCR instead
# No NVIDIA GPU (e.g. a Raspberry Pi)?  Use the CPU service:  SERVICE=dev-cpu bash scripts/bootstrap.sh
# Safe to re-run: it skips what's already done.
set -e
step() { echo; echo "==================== $1"; }

if grep -qi "raspberry pi" /proc/device-tree/model 2>/dev/null; then
    export INSTALL_GAZEBO=${INSTALL_GAZEBO:-no}
    SERVICE=${SERVICE:-dev-cpu}
    echo "Raspberry Pi detected: INSTALL_GAZEBO=$INSTALL_GAZEBO, service=$SERVICE"
fi
SERVICE=${SERVICE:-dev}
REMOTE_IMAGE=ghcr.io/pluto-swarm-26/drona_swarm:dev
PULL=0
for arg in "$@"; do
    case "$arg" in
        --pull) PULL=1 ;;
        -h|--help) sed -n '2,6p' "$0"; exit 0 ;;
        *) echo "Unknown option: $arg   (usage: bash scripts/bootstrap.sh [--pull])"; exit 1 ;;
    esac
done

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS_SRC="$(dirname "$REPO")"
cd "$REPO"

step "0/5  Sanity checks"
[ "$(basename "$WS_SRC")" = src ] || { echo "Repo must be at <workspace>/src/drona_swarm (found $REPO)"; exit 1; }
docker info >/dev/null 2>&1 || { echo "Docker not usable without sudo. Log out/in after install, or run: newgrp docker"; exit 1; }
echo "Workspace: $(dirname "$WS_SRC")  ->  /ws in the container"

if [ $PULL = 1 ]; then
    gh_fix() {
        echo "$1"
        echo "Fix, then rerun bootstrap with --pull:"
        echo "    $2"
        exit 1
    }
    command -v gh >/dev/null || gh_fix "GitHub CLI (gh) is not installed." \
        "sudo apt install gh   &&   gh auth login -h github.com -s read:packages"
    gh auth status -h github.com >/dev/null 2>&1 || gh_fix "gh is not logged in to github.com." \
        "gh auth login -h github.com -s read:packages"
    SCOPES=$(gh api -i user 2>/dev/null | tr -d '\r' | awk 'tolower($1)=="x-oauth-scopes:" {$1=""; print}')
    if [ -n "$SCOPES" ] && ! echo "$SCOPES" | grep -qE '(read|write):packages'; then
        gh_fix "Your gh token lacks read:packages (it has:$SCOPES)." \
            "gh auth refresh -h github.com -s read:packages     (if that complains about the account name: gh auth login -h github.com -s read:packages)"
    fi
    echo "gh: logged in as $(gh api user --jq .login), packages scope OK"
fi

step "1/5  Drona's pluto_ros2_package (for custom_msgs)"
if [ -d "$WS_SRC/pluto_ros2_package" ]; then echo "already cloned"
else git clone https://github.com/DronaAviation/pluto_ros2_package.git "$WS_SRC/pluto_ros2_package"; fi

export UID; export GID=$(id -g)
xhost +local:docker >/dev/null 2>&1 || true
if [ $PULL = 1 ]; then
    step "2/5  Pull the prebuilt dev image from GHCR"
    trap 'docker logout ghcr.io >/dev/null 2>&1 || true' EXIT     # never leave the token in ~/.docker/config.json
    gh auth token | docker login ghcr.io -u "$(gh api user --jq .login)" --password-stdin >/dev/null 2>&1 \
        || { echo "docker login to ghcr.io failed. Check: gh auth status"; exit 1; }
    docker pull "$REMOTE_IMAGE" \
        || { echo "Pull failed. You need read access to github.com/pluto-swarm-26/drona_swarm (ask a team admin)."; exit 1; }
    docker tag "$REMOTE_IMAGE" drona_swarm:dev
    docker logout ghcr.io >/dev/null
    trap - EXIT
    echo "Tagged $REMOTE_IMAGE as drona_swarm:dev; logged out of ghcr.io"
    if [ "$UID" != 1000 ] || [ "$GID" != 1000 ]; then
        echo "WARNING: the prebuilt image's 'dev' user is UID/GID 1000, yours is $UID/$GID."
        echo "         Files you create in /ws may be owned by the wrong user. Build locally instead: bash scripts/bootstrap.sh"
    fi
else
    step "2/5  Build the dev image (first time: 15-30 min)"
    docker compose build "$SERVICE"
fi

step "3/5  Start the container"
if [ $PULL = 1 ]; then
    docker compose up -d --force-recreate "$SERVICE"     # make sure the container runs the image just pulled
else
    docker compose up -d "$SERVICE"
fi

step "4/5  colcon build inside the container"
docker compose exec "$SERVICE" bash -ic 'cd /ws && colcon build --symlink-install'

step "5/5  Environment check"
docker compose exec "$SERVICE" bash -ic 'bash /ws/src/drona_swarm/scripts/check_env.sh' || true

echo
echo "Done. To work:   docker compose exec $SERVICE bash      (from $REPO)"
echo "GUI test inside: gz sim -r shapes.sdf"
echo "To stop:         docker compose down"
