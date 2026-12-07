# ros2-autonomous-robot

A differential-drive mobile robot in simulation that avoids obstacles using a 2D LiDAR, built with
**ROS 2 Humble**, **C++**, **Gazebo Fortress**, **RViz2** and **Docker**.

The interesting part is the architecture: the avoidance controller is a pure C++ library wrapped by a
thin ROS 2 node, talks only through standard interfaces (`LaserScan` in, `Twist` out) and is therefore
independent of the simulator. It fails safe (explicit zero velocity on missing, stale or invalid sensor
data) and is covered by unit, closed-loop and integration tests.

> **Status:** see [docs/VERIFICATION_STATUS.md](docs/VERIFICATION_STATUS.md) for exactly what has been
> executed and what has not. In short: the controller logic, simulator model and consistency checks are
> tested; the ROS 2 node build, the Docker image and the Gazebo run are **not yet verified** and are the
> first things to check on your machine.

## Features

* LiDAR-based obstacle avoidance state machine: `CRUISING → TURNING → CRUISING`, `BLOCKED` when
  enclosed, `NO_DATA` / `INVALID_DATA` safe stops.
* Speed scales with obstacle distance; turn direction is chosen from measured side clearance, with
  hysteresis to avoid dithering.
* Robust input handling per REP-117 (`NaN`, `±inf`, out-of-range values, empty or malformed scans).
* All tuning values are validated ROS 2 parameters, changeable at runtime (inconsistent sets are rejected).
* Typed status topic (`ar_interfaces/msg/ControllerStatus`).
* Guaranteed zero-velocity command on shutdown (SIGINT/SIGTERM).
* Two interchangeable simulators with the same ROS interface: **Gazebo Fortress** (gpu_lidar +
  DiffDrive via `ros_gz_bridge`) and a **lightweight 2D simulator** (no GPU/rendering needed; used for CI
  and for isolating problems).
* RViz2 configuration (RobotModel, LaserScan, Odometry, TF).
* Docker/Compose development environment; X11 via a per-session cookie (no `xhost +`).

## Architecture (short)

```
Gazebo (gpu_lidar, DiffDrive) ──ros_gz_bridge──►  /scan ──► obstacle_avoidance ──► /cmd_vel ──ros_gz_bridge──► Gazebo
        or  lite_sim  ◄────────────────────────────────────────────────────────────────────────────────────────┘
                                         └──► ~/status (ControllerStatus)       TF: odom → base_link → lidar_link
```

Full description (state machine, topics, QoS, frames, parameters, test strategy):
[docs/ARCHITECTURE.md](docs/ARCHITECTURE.md).

## Technology stack

Ubuntu 22.04 (host and container) · ROS 2 Humble · Gazebo Fortress (`ros-humble-ros-gz-*`) · C++17 ·
CMake/ament_cmake · colcon · GoogleTest, pytest, launch_testing · RViz2 · Docker + Compose v2.

## Repository structure

```
ros2-autonomous-robot/
├── Dockerfile, docker-compose*.yml, .dockerignore, .env.example
├── docker/entrypoint.sh            sources ROS + workspace, then exec
├── scripts/
│   ├── host_preflight.sh           READ-ONLY host checks (Docker, disk space, display, GPU)
│   ├── host_setup.sh               writes .env + X cookie file (no sudo, no system changes)
│   ├── ros_exec.sh                 run a command in the container with ROS sourced
│   ├── build.sh  run_tests.sh      (in container) colcon build / test
│   ├── run_gazebo.sh run_lite.sh   (in container) start a simulation
│   └── check_system.sh             (in container) runtime verification of the live system
├── tools/run_core_tests.sh         ROS-independent tests (g++, cmake, gtest, pytest)
├── docs/                           ARCHITECTURE, DOCKER_DATA_ROOT, VERIFICATION_STATUS
└── src/
    ├── ar_interfaces/              ControllerStatus.msg
    ├── ar_controller/              avoidance_logic (pure C++), ROS node, params, launch, tests
    ├── ar_sim_lite/                world_model (ray casting/kinematics), lite_sim_node, tests
    └── ar_bringup/                 URDF, Gazebo world (SDF), bridge configs, RViz config, launch, tests
```

## Prerequisites

* Ubuntu 22.04 with a graphical session (Xorg, or Wayland with Xwayland), x86_64.
* Docker Engine with the Compose v2 plugin; your user in the `docker` group.
* `xauth` on the host (normally present on desktop Ubuntu).
* **Free disk space where Docker stores its data: ≈ 12 GB recommended** (the final image is estimated at
  3.5–5 GB plus transient build space; these are estimates, not measurements).
  If Docker's data-root is on a small partition, read
  [docs/DOCKER_DATA_ROOT.md](docs/DOCKER_DATA_ROOT.md) **before** building. Nothing in this project changes
  Docker's configuration, deletes data or prunes anything.
* Optional: NVIDIA Container Toolkit if you want NVIDIA rendering (not installed or required by the project).

No ROS 2 installation on the host is needed; everything runs in the container.

## Installation

```bash
unzip ros2-autonomous-robot.zip && cd ros2-autonomous-robot   # or: git clone <your repo> && cd ...
chmod +x scripts/*.sh tools/*.sh docker/*.sh                    # only needed if permissions were lost

./scripts/host_preflight.sh     # 1. read-only checks. Fix any [FAIL] first (especially free disk space).
./scripts/host_setup.sh         # 2. writes .env (UID/GID, rendering mode) and the X cookie. Safe, no sudo.
docker compose build            # 3. builds the image (first time: downloads packages, several minutes)
docker compose up -d            # 4. starts the idle dev container "ar-dev"
./scripts/ros_exec.sh scripts/build.sh      # 5. colcon build inside the container
```

`host_setup.sh` picks the rendering mode automatically (`--gpu auto|dri|nvidia|software`):
Intel/AMD via `/dev/dri`, NVIDIA if the NVIDIA runtime is registered, otherwise software rendering. Override
with e.g. `./scripts/host_setup.sh --gpu software --force`.

After every re-login or reboot refresh the X cookie: `./scripts/host_setup.sh --refresh-x11`.

## Running the simulation

**Quickest path – no Gazebo (always try this first):**

```bash
./scripts/ros_exec.sh scripts/run_lite.sh            # lite_sim + controller + RViz2
```

**Gazebo Fortress:**

```bash
./scripts/ros_exec.sh scripts/run_gazebo.sh          # Gazebo GUI + bridges + controller + RViz2
./scripts/ros_exec.sh scripts/run_gazebo.sh gui:=false rviz:=false   # headless server only
```

Launch arguments: `rviz:=true|false`, `controller:=true|false` (false = drive manually), and for Gazebo
`gui:=true|false`, `headless_rendering:=true|false`. Stop with `Ctrl+C`; the controller publishes a final
zero velocity.

The robot starts at (−4, −1) facing a box, so avoidance is visible within seconds.

**Check the live system** (second terminal):

```bash
./scripts/ros_exec.sh scripts/check_system.sh
./scripts/ros_exec.sh ros2 topic echo /obstacle_avoidance/status --field state_name
./scripts/ros_exec.sh ros2 param list /obstacle_avoidance
```

**Shutdown:**

```bash
docker compose down        # stops and removes the container only (the image stays; nothing else is touched)
# optional, removes only THIS project's image:  docker image rm ros2-autonomous-robot:humble
```

## Running tests

```bash
./scripts/ros_exec.sh scripts/run_tests.sh                           # everything via colcon (~1-2 min + 45 s closed loop)
./scripts/ros_exec.sh scripts/run_tests.sh --packages-select ar_controller   # one package
./tools/run_core_tests.sh                                            # ROS-independent subset, no Docker needed
```

| Suite | Covers |
|---|---|
| `ar_controller` `test_avoidance_logic` | validity handling (NaN/inf/out-of-range/empty), turning, hysteresis, safe stop, timeouts, BLOCKED, command bounds over 20 000 random scans |
| `ar_controller` `test_controller_node` | real node over DDS: stop without data, cruise, avoid, stale-scan stop, runtime parameters, safe-stop |
| `ar_controller` `test_config_files` | `controller.yaml` ↔ C++ parameter struct |
| `ar_sim_lite` `test_world_model`, `test_closed_loop_core` | ray casting & kinematics; no-collision closed loop (noise, dropout, outage, enclosure) |
| `ar_bringup` `test_world_consistency` | SDF ↔ lite-sim YAML ↔ URDF ↔ bridge configs |
| `ar_bringup` `test_closed_loop` | launch test: real executables, 40 s, zero collisions, clean exit |

## Manual verification in Gazebo

1. `run_gazebo.sh`: Gazebo shows a 10 m arena with boxes and cylinders and a blue robot; RViz2 shows the
   robot model, red scan points and odometry arrows.
2. The robot drives forward, **slows down** at ~1.3 m from the box, **stops and turns** at ~0.6 m (state
   `TURNING`), then resumes (`CRUISING`).
3. Optional: try placing something new in front of the robot from Gazebo's GUI (the arena obstacles are `static` models, so moving those may not work; spawning a new box from the *Resource Spawner* is the safer test). The robot must react.
4. Fault injection – kill the sensing bridge only:
   `./scripts/ros_exec.sh pkill -f __node:=sensor_bridge` → within ~0.5 s the status becomes `NO_DATA`
   and `/cmd_vel` is zero (the command bridge is a separate process, so the stop still reaches the robot).
5. Runtime parameters: `ros2 param set /obstacle_avoidance linear_speed 0.15` is applied;
   `ros2 param set /obstacle_avoidance slow_down_distance 0.3` is rejected with a reason.
6. Wheel direction sanity check: `run_gazebo.sh controller:=false`, then
   `ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}"` must drive the robot **forward**.

## ROS 2 interface

| Topic | Type | Direction |
|---|---|---|
| `/scan` | `sensor_msgs/msg/LaserScan` | simulator → controller, RViz |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | controller → simulator |
| `/obstacle_avoidance/status` | `ar_interfaces/msg/ControllerStatus` | controller → |
| `/odom`, `/tf`, `/joint_states` | `nav_msgs/Odometry`, `tf2_msgs/TFMessage`, `sensor_msgs/JointState` | simulator → |
| `/clock` | `rosgraph_msgs/msg/Clock` | Gazebo → (Gazebo mode, `use_sim_time`) |
| `/lite_sim/collisions` | `std_msgs/msg/Int32` | lite_sim → (tests) |

Frames: `odom → base_link → {left_wheel_link, right_wheel_link, lidar_link}`. No `map` frame (no localisation).

Controller parameters (node `obstacle_avoidance`, defaults in `src/ar_controller/config/controller.yaml`):
`linear_speed 0.30`, `angular_speed 0.80`, `safe_distance 0.60`, `slow_down_distance 1.30`,
`emergency_distance 0.32`, `min_speed_ratio 0.25`, `min_detection_distance 0.10`, `front_half_angle_deg 35`,
`corridor_half_width 0.35`, `side_sector_max_deg 100`, `clearance_cap 3.0`, `clear_margin 0.20`,
`min_valid_ratio 0.30`, `scan_timeout 0.50`, `turn_timeout 12.0`, `blocked_retry_period 5.0`,
`control_rate_hz 20.0` (read-only). Meaning of each: [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md#parameters).

## Troubleshooting

| Symptom | What to do |
|---|---|
| `no space left on device` during build | Docker's data-root partition is too small → [docs/DOCKER_DATA_ROOT.md](docs/DOCKER_DATA_ROOT.md). Don't use `docker system prune`. |
| `permission denied` talking to Docker | Your user must be in the `docker` group (re-login after adding). |
| `Run ./scripts/host_setup.sh first` from compose | `.env` is missing – run `./scripts/host_setup.sh`. |
| `cannot connect to display` / Qt `xcb` plugin errors | `./scripts/host_setup.sh --refresh-x11`. If the cookie is empty (some Wayland setups), use the narrow fallback `xhost +SI:localuser:$(id -un)` on the host, and revoke with `xhost -SI:localuser:$(id -un)`. Do **not** use `xhost +`. |
| Gazebo window black, crashes, or lidar never publishes | Likely rendering. Test the ROS side with `run_lite.sh` first. Then try `./scripts/host_setup.sh --gpu software --force`, `docker compose up -d --force-recreate` (slow but robust), or the NVIDIA mode if you have the toolkit. |
| Gazebo runs slowly (low real-time factor) | Software rendering; use `gui:=false`, or the lite simulator. |
| `docker compose` fails on `/dev/dri` | The host has no `/dev/dri`: use `--gpu software` or `--gpu nvidia`. |
| Scan frame warning in `check_system.sh` | Report what `ros2 topic echo --once /scan --field header.frame_id` prints; the TF alias normally covers it. |
| Parameter YAML rejected | Numbers must be floats (`3.0`, not `3`). |
| Docker installed as a snap | Paths and X11 access differ; this project is not set up for it. |
| `colcon build` fails | The C++ ROS code was never compiled before this repository was handed over (see VERIFICATION_STATUS). Please capture the first error. |
| Nodes don't see each other | Everything runs in one container; use `./scripts/ros_exec.sh` for every extra terminal. |

## Limitations

* Reactive local avoidance only: no mapping, localisation, global planning or goal-seeking, so the robot
  wanders and may revisit areas. Dead-end escape is limited to turn-in-place plus `BLOCKED` retry.
* 2D, single LiDAR plane at 0.175 m: obstacles above or below it are invisible. Static obstacles only.
* Narrow passages (< ~0.7 m) cause continuous turning. Turning in place assumes the robot radius (0.25 m) is free.
* Parameters were tuned in the 2D closed-loop model, not in Gazebo physics.
* The lite simulator is a kinematic model with an analytic world, not a physics engine.
* Gazebo Fortress is the Gazebo release paired with ROS 2 Humble's binary packages; check upstream for its support status.
* The URDF (RViz/TF) and SDF (Gazebo) robot descriptions are separate files kept in sync by a test, not generated from one source.

## Future improvements

Lifecycle-managed controller with activation gating · Nav2 integration (SLAM Toolbox + local planner with
this controller as a safety layer) · velocity smoothing / DWA-style trajectory scoring · dynamic obstacles ·
3D LiDAR or depth camera · single-source robot description (xacro → URDF + SDF) · CI pipeline running
`tools/run_core_tests.sh` and the container tests · diagnostics + `rosbag2` recording · migration to a newer
ROS 2 / Gazebo pair.
