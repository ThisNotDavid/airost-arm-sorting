#!/usr/bin/env bash
# Build (first run only) and start the AIROST Lyrical container.
# Usage:  docker/run.sh          -> start / attach
#         docker/run.sh rebuild  -> force rebuild the image
set -e

IMAGE=airost-lyrical
NAME=airost
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
WS="$(dirname "$SCRIPT_DIR")"   # repo root = colcon workspace, mounted as ~/ws
mkdir -p "$WS/src"

if [[ "$1" == "rebuild" ]] || ! docker image inspect "$IMAGE" >/dev/null 2>&1; then
  docker build \
    --build-arg USER_UID="$(id -u)" \
    --build-arg USER_GID="$(id -g)" \
    -t "$IMAGE" "$SCRIPT_DIR"
  # A running container still uses the old image, so remove it.
  # rm -f, not stop: stop returns before --rm frees the name for docker run below.
  docker rm -f "$NAME" >/dev/null 2>&1 || true
fi

# If the container is already running, open another shell in it
if docker ps --format '{{.Names}}' | grep -qx "$NAME"; then
  exec docker exec -it "$NAME" bash
fi

# Let only your own user draw windows. The container runs with your UID, so it is
# allowed too. +local: would let every local process in. Works under XWayland too.
xhost +SI:localuser:"$(id -un)" >/dev/null

# Without the NVIDIA Container Toolkit, --gpus fails, so Mesa renders in software instead
GPU=()
if docker info 2>/dev/null | grep -q nvidia; then
  GPU=(--gpus all -e NVIDIA_DRIVER_CAPABILITIES=all -e __NV_PRIME_RENDER_OFFLOAD=1 -e __GLX_VENDOR_LIBRARY_NAME=nvidia)
fi

# ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST keeps ROS 2 discovery off the lab Wi-Fi, so other people's
# nodes on domain 0 can't see or drive yours. Remove it for a networked robot.
# QT_ENABLE_HIGHDPI_SCALING=0: with a fractional scale (GNOME text scaling sets Xft.dpi), RViz's 3D
# view flips between its logical and device-pixel sizes about 900 times a second, which flickers.
# QT_SCREEN_SCALE_FACTORS=1 doesn't stop it.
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
