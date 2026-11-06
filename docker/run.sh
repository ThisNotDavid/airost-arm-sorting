#!/usr/bin/env bash
# Build (first run only) and start the AIROST Humble container.
# Usage:  docker/run.sh          -> start / attach
#         docker/run.sh rebuild  -> force rebuild the image
set -e

IMAGE=airost-humble
NAME=airost
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
WS="$(dirname "$SCRIPT_DIR")"   # repo root = colcon workspace, mounted as ~/ws
mkdir -p "$WS/src"

if [[ "$1" == "rebuild" ]] || ! docker image inspect "$IMAGE" >/dev/null 2>&1; then
  docker build \
    --build-arg USER_UID="$(id -u)" \
    --build-arg USER_GID="$(id -g)" \
    -t "$IMAGE" "$SCRIPT_DIR"
fi

# If the container is already running, open another shell in it
if docker ps --format '{{.Names}}' | grep -qx "$NAME"; then
  exec docker exec -it "$NAME" bash
fi

# Allow the container to draw windows (works under XWayland too)
xhost +local:docker >/dev/null

docker run -it --rm \
  --name "$NAME" \
  --net=host --ipc=host \
  --gpus all \
  -e DISPLAY="$DISPLAY" \
  -e QT_X11_NO_MITSHM=1 \
  -e NVIDIA_DRIVER_CAPABILITIES=all \
  -e __NV_PRIME_RENDER_OFFLOAD=1 \
  -e __GLX_VENDOR_LIBRARY_NAME=nvidia \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v "$WS":/home/david/ws \
  "$IMAGE"
