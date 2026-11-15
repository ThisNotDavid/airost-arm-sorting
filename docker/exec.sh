#!/usr/bin/env bash
# Run one command inside the running "airost" container, with ROS 2 Humble,
# Gazebo and this workspace's install/ sourced. Start the container first with
# ./docker/run.sh in another terminal.
#
# Usage:  docker/exec.sh colcon build --symlink-install
#         docker/exec.sh ros2 topic list
#         docker/exec.sh bash -c "ros2 pkg list | grep moveit"
set -e

NAME=airost
if ! docker ps --format '{{.Names}}' | grep -qx "$NAME"; then
  echo "Container '$NAME' is not running. Start it with ./docker/run.sh in another terminal." >&2
  exit 1
fi

# Arguments are passed through "$@" so quoting is preserved.
docker exec -w /home/david/ws "$NAME" bash -c '
  source /opt/ros/humble/setup.bash
  source /usr/share/gazebo/setup.sh
  [ -f install/setup.bash ] && source install/setup.bash
  exec "$@"
' bash "$@"
