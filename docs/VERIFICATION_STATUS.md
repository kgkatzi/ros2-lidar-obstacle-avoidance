# Verification status

An honest record of what has and has not been verified. It was produced in an environment **without
ROS 2, Docker or Gazebo** (GCC, CMake, GoogleTest, Python and read access to upstream GitHub
repositories only). Nothing below claims more than was actually done.

## Executed and passing

| Check | Result |
|---|---|
| `ar_controller_core` unit tests (31 tests: validity handling, hysteresis, safe-stop, timeouts, corridor logic, limits property test over 20 000 random scans) | passed |
| World model tests (12 tests) | passed |
| Closed-loop tests without ROS (5 tests: no collisions from many start poses, noisy/dropout scans, sensor outage, enclosed robot) | passed |
| Same tests under AddressSanitizer + UBSan | passed, no findings |
| Static pytest checks (11 tests: YAML ↔ C++ params, SDF ↔ lite-sim YAML ↔ URDF ↔ bridge configs); mutation-tested to confirm they fail on drift | passed |
| Extra one-off sweep (not shipped): hundreds of randomised, noisy runs | worst clearance 0.336 m with a 0.25 m robot radius; no collisions |
| SDF validated element-by-element against the SDF 1.8 schema (sdformat `sdf12`) | no problems, except the free-form plugin payloads (by design) and `ignition_frame_id` (custom element read by gz-sensors) |
| Python syntax / undefined names (pyflakes) for launch files and tests; `bash -n` and shellcheck for scripts | clean (shellcheck: informational notes only) |
| `scripts/host_setup.sh` and `host_preflight.sh` exercised as an unprivileged user (no overwrite, `.env.bak` on `--force`, cookie file mode 600, X cookie extraction with a fake cookie) | worked |

Reproduce the ROS-independent part anywhere: `./tools/run_core_tests.sh`.

## Verified against upstream sources (not by running)

* All ROS apt packages used exist in the Humble rosdistro (`ros-humble-ros-gz-sim`, `-ros-gz-bridge`, `rviz2`, `launch-testing-ros`, ...).
* `ros_gz` `humble` branch targets Gazebo **Fortress**; launch file `gz_sim.launch.py` and bridge `config_file` YAML keys (`ros_topic_name`, `gz_topic_name`, `ros_type_name`, `gz_type_name`, `direction`) exist; bridge accepts `ignition.msgs.*` type names.
* Fortress plugin file names/aliases and DiffDrive tags (`frame_id`, `child_frame_id`, `tf_topic` default, ...) exist in `ign-gazebo6`; `JointStatePublisher` default topic is `/world/<w>/model/<m>/joint_state`.
* rclcpp Humble provides `init(..., SignalHandlerOptions)`, `create_timer(node, clock, Duration, cb)`, `add_on_set_parameters_callback`; `ament_export_targets` namespaces targets as `<pkg>::<target>`.
* Official image `ros:humble-ros-base-jammy` exists and contains colcon/build-essential/git.

## NOT verified (you will find out on first run)

| Item | Risk / what to look at |
|---|---|
| **C++ ROS code was never compiled** (`controller_node.cpp`, `main.cpp`, `lite_sim_node.cpp`) | It was written against verified Humble APIs and reviewed, but a compile error or warning is possible. `colcon build` is the first real check. |
| `test_controller_node.cpp`, `test_closed_loop.py` (launch test) never executed | Timing-based tests: DDS discovery waits are bounded; if flaky, report which one. |
| `docker compose build` | Package availability was checked in the rosdistro, not by installing. Image size figures are estimates. |
| Gazebo runs at all in your container | Depends on your GPU/driver. Software rendering (llvmpipe) may be slow or fail with ogre2. Use `scripts/run_lite.sh` to separate controller/ROS problems from rendering problems. |
| Scan `frame_id` = `lidar_link` | Relies on `<ignition_frame_id>`; `check_system.sh` prints what actually arrives; an identity-TF alias covers the default name. |
| DiffDrive wheel direction / physics stability (caster friction, step size) | Copied from the official Fortress example's conventions; check the robot drives *forward* on positive `linear.x`. |
| Behaviour tuning in Gazebo | Tuned in the 2D closed-loop model, not in Gazebo physics. |
| RViz config | Written by hand; unknown keys are ignored by RViz, but displays may need a tweak (QoS settings are the usual suspect). |
| X11 / Wayland GUI forwarding on your machine | Depends on your session; fallbacks are in the README. |
| Real-time factor, CPU load | Unknown until run. |
