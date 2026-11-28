#!/usr/bin/env bash
set -e

NAME=airost
if ! docker ps --format '{{.Names}}' | grep -qx "$NAME"; then
  echo "Container '$NAME' is not running. Start it with ./docker/run.sh in another terminal." >&2
  exit 1
fi

docker exec -i -w /home/david/ws "$NAME" bash -c '
  source /opt/ros/lyrical/setup.bash
  [ -f install/setup.bash ] && source install/setup.bash
  exec "$@"
' bash "$@"
