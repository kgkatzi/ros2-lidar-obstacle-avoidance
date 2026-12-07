#!/usr/bin/env bash
# (inside the container, in a SECOND terminal while a simulation is running)
# Runtime verification of the live system: nodes, topics, data flow, TF, command limits.
#   ./scripts/ros_exec.sh scripts/check_system.sh
pass=0; failn=0
ok()   { echo "  [PASS] $*"; pass=$((pass+1)); }
bad()  { echo "  [FAIL] $*"; failn=$((failn+1)); }
info() { echo "  [info] $*"; }
got()  { timeout "${2:-10}" ros2 topic echo --once "${@:3}" "$1" 2>/dev/null; }   # got <topic> <timeout> [extra args]

echo "== Nodes"
nodes=$(timeout 10 ros2 node list 2>/dev/null)
for n in /obstacle_avoidance /robot_state_publisher; do
  echo "$nodes" | grep -qx "$n" && ok "node $n" || bad "node $n missing"
done
if echo "$nodes" | grep -qx /lite_sim; then info "simulator: lite_sim"
elif echo "$nodes" | grep -qx /sensor_bridge; then ok "node /sensor_bridge (Gazebo)"; echo "$nodes" | grep -qx /command_bridge && ok "node /command_bridge" || bad "node /command_bridge missing"
else bad "no simulator found (neither /lite_sim nor /sensor_bridge)"; fi

echo "== Data flow (one message each)"
for t in /scan /odom /tf /joint_states /cmd_vel /obstacle_avoidance/status; do
  extra=(); [ "$t" = /scan ] && extra=(--qos-reliability best_effort)
  got "$t" 10 --no-arr "${extra[@]}" >/dev/null && ok "$t publishes" || bad "$t: no message within 10 s"
done

echo "== Scan frame"
fid=$(got /scan 10 --field header.frame_id --qos-reliability best_effort | head -1)
[ "$fid" = "lidar_link" ] && ok "scan frame_id = lidar_link" || info "scan frame_id = '${fid}' (expected lidar_link; the alias TF 'ar_robot/base_link/lidar' covers the Gazebo default)"

echo "== TF"
for pair in "odom base_link" "base_link lidar_link"; do
  out=$(timeout 15 ros2 run tf2_ros tf2_echo $pair 2>&1 | head -30)
  echo "$out" | grep -q "Translation" && ok "TF ${pair/ / -> }" || bad "TF ${pair/ / -> } not available"
done

echo "== Controller status and command limits"
state=$(got /obstacle_avoidance/status 10 --field state_name | head -1)
[ -n "$state" ] && info "controller state: $state" || bad "no controller state"
lin=$(got /cmd_vel 10 --field linear.x | head -1); ang=$(got /cmd_vel 10 --field angular.z | head -1)
info "latest cmd_vel: linear.x=${lin:-?}  angular.z=${ang:-?}"
awk -v l="${lin:-9}" -v a="${ang:-9}" 'BEGIN {exit !(l >= 0 && l <= 0.30001 && a >= -0.80001 && a <= 0.80001)}' \
  && ok "cmd_vel within default limits (0 <= v <= 0.30, |w| <= 0.80)" || bad "cmd_vel outside default limits (or limits were changed on purpose)"

echo "== Parameters"
timeout 10 ros2 param get /obstacle_avoidance safe_distance 2>/dev/null | sed 's/^/  /' || bad "cannot read parameters"

echo; echo "RESULT: ${pass} passed, ${failn} failed"
[ "$failn" -eq 0 ]
