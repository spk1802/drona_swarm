#!/usr/bin/env bash
set -e
containers=${1:-$(docker ps --format '{{.Names}}' | grep '^drona_dev' || true)}
[ -n "$containers" ] || { echo "No running drona_dev* container."; exit 1; }
shopt -s nullglob
nodes=(/dev/video*)
[ ${#nodes[@]} -gt 0 ] || { echo "No /dev/video* on the host. Is the camera plugged in?"; exit 1; }

for c in $containers; do
  for n in "${nodes[@]}"; do
    maj=$((16#$(stat -c '%t' "$n"))); min=$((16#$(stat -c '%T' "$n")))
    docker exec -u root "$c" bash -c "[ -e $n ] || mknod -m 666 $n c $maj $min"
  done
  echo "$c: ${#nodes[@]} video nodes present"
done
