#!/usr/bin/env bash
# (inside the container) Run all colcon tests and print a per-test summary.
# Includes the ~45 s closed-loop launch test. Use  --packages-select ar_controller  to limit.
set -eo pipefail
cd /ws
colcon test --event-handlers console_direct+ "$@" || true
colcon test-result --verbose
