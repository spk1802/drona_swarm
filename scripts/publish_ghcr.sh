#!/usr/bin/env bash
set -euo pipefail

die() { echo "ERROR: $*" >&2; exit 1; }

NS="${1:-}"
[ -n "$NS" ] || die "usage: bash scripts/publish_ghcr.sh <namespace>   (GitHub org or user, e.g. pluto-swarm-26)"
[[ "$NS" =~ ^[a-z0-9]([a-z0-9-]*[a-z0-9])?$ ]] || die "namespace '$NS' must be lowercase letters, digits and dashes (GHCR rule)"

cd "$(dirname "$0")/.."
LOCAL=drona_swarm:dev
REMOTE=ghcr.io/$NS/drona_swarm
DATE_TAG=dev-$(date +%Y%m%d)

IMAGE_ID=$(docker image inspect --format '{{.Id}}' "$LOCAL" 2>/dev/null) \
    || die "$LOCAL not found. Build it first: docker compose build dev"
echo "Image:     $LOCAL  ${IMAGE_ID:7:12}"

SRC=$(docker image inspect --format '{{index .Config.Labels "org.opencontainers.image.source"}}' "$LOCAL")
if [[ "$SRC" != "https://github.com/$NS/"* ]]; then
    echo "WARNING: image label org.opencontainers.image.source='$SRC' is not under github.com/$NS/;"
    echo "         the package will not be linked to a repo automatically."
fi
if docker image inspect --format '{{json .Descriptor}}' "$LOCAL" 2>/dev/null | grep -q 'image.index'; then
    echo "WARNING: $LOCAL is an OCI index (provenance attestation attached), so GHCR will not"
    echo "         auto-link the package to the repo. Rebuild with: docker compose build dev"
fi

CFG="${DOCKER_CONFIG:-$HOME/.docker}/config.json"
if ! { [ -f "$CFG" ] && grep -q '"ghcr.io"' "$CFG"; }; then
    cat >&2 <<EOF
ERROR: not logged in to ghcr.io. Log in yourself, then rerun this script:

    gh auth refresh -h github.com -s write:packages,read:packages
    gh auth token | docker login ghcr.io -u <your-github-username> --password-stdin

(or use a personal access token with only write:packages instead of the gh token)
EOF
    exit 1
fi
echo "Registry:  logged in to ghcr.io ($CFG)"

RUNNING=$(docker inspect --format '{{.Image}}' drona_dev 2>/dev/null || true)
[ -n "$RUNNING" ] || die "container drona_dev is not running. Start it: docker compose up -d dev"
[ "$RUNNING" = "$IMAGE_ID" ] \
    || die "drona_dev runs an older image than $LOCAL. Recreate it: docker compose up -d --force-recreate dev"
echo "Checking environment in drona_dev ..."
docker compose exec -T dev bash /ws/src/drona_swarm/scripts/check_env.sh \
    || die "check_env.sh failed; not pushing"

docker tag "$LOCAL" "$REMOTE:dev"
docker tag "$LOCAL" "$REMOTE:$DATE_TAG"
docker push "$REMOTE:dev"
docker push "$REMOTE:$DATE_TAG"

echo
echo "Pushed:  $REMOTE:dev"
echo "         $REMOTE:$DATE_TAG"
docker image inspect --format '{{range .RepoDigests}}Digest:  {{.}}{{println}}{{end}}' "$LOCAL" | grep "$REMOTE" || true
