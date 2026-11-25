#!/usr/bin/env bash
set -e

IMAGE=airost-lyrical
NAME=airost
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
WS="$(dirname "$SCRIPT_DIR")"

if [[ "$1" == "rebuild" ]] || ! docker image inspect "$IMAGE" >/dev/null 2>&1; then
  docker build \
    --build-arg USER_UID="$(id -u)" \
    --build-arg USER_GID="$(id -g)" \
    -t "$IMAGE" "$SCRIPT_DIR"
  docker rm -f "$NAME" >/dev/null 2>&1 || true
fi

if docker ps --format '{{.Names}}' | grep -qx "$NAME"; then
  exec docker exec -it "$NAME" bash
fi

xhost +SI:localuser:"$(id -un)" >/dev/null

GPU=()
if docker info 2>/dev/null | grep -q nvidia
then
  GPU=(--gpus all -e NVIDIA_DRIVER_CAPABILITIES=all -e __NV_PRIME_RENDER_OFFLOAD=1 -e __GLX_VENDOR_LIBRARY_NAME=nvidia)
fi

docker run -it --rm \
  --name "$NAME" \
  --net=host --ipc=host \
  "${GPU[@]}" \
  -e DISPLAY="$DISPLAY" \
  -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  -e QT_X11_NO_MITSHM=1 \
  -e QT_ENABLE_HIGHDPI_SCALING=0 \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v "$WS":/home/david/ws \
  "$IMAGE"
