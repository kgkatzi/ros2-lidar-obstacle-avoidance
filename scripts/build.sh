#!/usr/bin/env bash
# (inside the container) Build all packages. Usage: ./scripts/ros_exec.sh scripts/build.sh [colcon args]
set -eo pipefail
cd /ws
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release --event-handlers console_cohesion+ "$@"
echo "Build finished. In a shell inside the container: source /ws/install/setup.bash"
