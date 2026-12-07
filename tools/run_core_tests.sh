#!/usr/bin/env bash
# Builds and runs the ROS-independent tests: controller logic, world model, closed-loop simulation,
# plus the static consistency checks (pytest). No ROS, Gazebo or Docker needed.
# Requires on the machine running it: g++ (C++17), cmake, libgtest-dev, python3 + pytest + pyyaml.
# (Inside the Docker image the colcon tests cover the same ground; this is for quick checks/CI.)
set -euo pipefail
cd "$(dirname "$0")/.."
for tool in cmake g++ python3; do command -v "$tool" >/dev/null || { echo "missing: $tool" >&2; exit 1; }; done

build_dir="${BUILD_DIR:-${TMPDIR:-/tmp}/ar_core_tests_build}"
cmake -S tools/standalone -B "$build_dir" -DCMAKE_BUILD_TYPE=Release
cmake --build "$build_dir" -j"$(nproc)"
(cd "$build_dir" && ctest --output-on-failure)

python3 -m pytest -q src/ar_controller/test/test_config_files.py src/ar_bringup/test/test_world_consistency.py
echo "All ROS-independent tests passed."
