#!/usr/bin/env bash
# Sources ROS 2 (and the workspace overlay if it was built) and then runs the given command.
# `docker compose exec` does NOT run the image ENTRYPOINT, so scripts/ros_exec.sh calls this explicitly.
set -e
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
if [ -f /ws/install/setup.bash ]; then
  # shellcheck disable=SC1091
  source /ws/install/setup.bash
fi
exec "$@"
