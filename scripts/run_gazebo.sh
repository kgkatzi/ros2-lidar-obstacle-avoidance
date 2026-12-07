#!/usr/bin/env bash
# (inside the container) Gazebo Fortress + bridges + controller + RViz2.  Extra args are passed to ros2 launch,
# e.g.  scripts/run_gazebo.sh gui:=false rviz:=false     or     scripts/run_gazebo.sh controller:=false
set -eo pipefail
exec ros2 launch ar_bringup sim_gazebo.launch.py "$@"
