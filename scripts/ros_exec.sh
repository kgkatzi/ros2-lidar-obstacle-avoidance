#!/usr/bin/env bash
# Run a command inside the running dev container with ROS 2 (and the workspace overlay) sourced.
#   ./scripts/ros_exec.sh ros2 topic list
#   ./scripts/ros_exec.sh scripts/build.sh
# Set NO_TTY=1 for non-interactive use (CI).
set -euo pipefail
cd "$(dirname "$0")/.."
flags=(); [ "${NO_TTY:-0}" = 1 ] && flags+=(-T)
exec docker compose exec "${flags[@]}" ros /ws/docker/entrypoint.sh "$@"
