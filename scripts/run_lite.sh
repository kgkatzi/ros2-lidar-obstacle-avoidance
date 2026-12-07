#!/usr/bin/env bash
# (inside the container) Gazebo-free simulation + controller + RViz2.  e.g.  scripts/run_lite.sh rviz:=false
set -eo pipefail
exec ros2 launch ar_bringup sim_lite.launch.py "$@"
