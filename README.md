# ros2-lidar-obstacle-avoidance

A differential-drive mobile robot in simulation that avoids obstacles using a 2D LiDAR, built with **ROS 2 Humble**, **C++17**, **Gazebo Fortress**, **RViz2**, and **Docker**.

The main focus is the software architecture: the obstacle avoidance controller is implemented as a standalone C++ library wrapped by a thin ROS 2 node. It communicates through standard ROS interfaces (`LaserScan` in, `Twist` out), keeping the controller independent of the simulator.

The controller implements fail-safe behavior, publishing zero velocity when sensor data is missing, stale, or invalid. The project includes unit, closed-loop, and integration tests.

> **Project status:** The controller, lightweight simulator, and Gazebo simulation have been implemented and tested. 
## Features

- LiDAR-based obstacle avoidance state machine: `CRUISING → TURNING → CRUISING`, with `BLOCKED`, `NO_DATA`, and `INVALID_DATA` states.
- Adaptive linear speed based on obstacle distance.
- Turn direction selection based on measured side clearance, with hysteresis to reduce oscillation.
- Robust LiDAR input handling according to REP-117, including `NaN`, infinities, out-of-range values, and malformed scans.
- Validated ROS 2 parameters, including runtime updates.
- Custom status message: `ar_interfaces/msg/ControllerStatus`.
- Zero-velocity command on controller shutdown.
- Two interchangeable simulation environments:
  - **Gazebo Fortress:** physics-based simulation using `gpu_lidar`, DiffDrive, and `ros_gz_bridge`.
  - **Lightweight 2D simulator:** no GPU or rendering required; useful for testing and isolating controller behavior.
- RViz2 visualization for RobotModel, LaserScan, Odometry, and TF.
- Docker-based development environment with X11 support.

## Obstacle Avoidance Demo

![Obstacle avoidance demonstration](docs/images/obstacle-avoidance.gif)

## Architecture

```text
Gazebo (gpu_lidar, DiffDrive) ──ros_gz_bridge──► /scan
                                                    │
                                                    ▼
                                             obstacle_avoidance
                                                    │
                                                    ▼
                                                 /cmd_vel
                                                    │
                                                    ▼
                                              ros_gz_bridge
                                                    │
                                                    ▼
                                                  Gazebo

Alternative: ar_sim_lite provides the same ROS interface without Gazebo.

Controller status: /obstacle_avoidance/status
TF: odom → base_link → lidar_link
```

For the complete architecture, state machine, topics, QoS settings, coordinate frames, parameters, and testing strategy, see [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md).

## Simulation

![Robot simulation in Gazebo](docs/images/robot-gazebo.png)

## Technology Stack

- Ubuntu 22.04
- ROS 2 Humble
- C++17
- Gazebo Fortress
- RViz2
- CMake / ament_cmake / colcon
- GoogleTest / pytest / launch_testing
- Docker and Docker Compose v2

## Repository Structure

```text
ros2-lidar-obstacle-avoidance/
├── docker/
│   └── entrypoint.sh
├── scripts/
│   ├── host_preflight.sh
│   ├── host_setup.sh
│   ├── ros_exec.sh
│   ├── build.sh
│   ├── run_tests.sh
│   ├── run_gazebo.sh
│   ├── run_lite.sh
│   └── check_system.sh
├── tools/
│   └── run_core_tests.sh
├── docs/
│   ├── ARCHITECTURE.md
│   ├── DOCKER_DATA_ROOT.md
└── src/
    ├── ar_interfaces/
    ├── ar_controller/
    ├── ar_sim_lite/
    └── ar_bringup/
```

## Prerequisites

- Ubuntu 22.04 with a graphical session (Xorg or Wayland with Xwayland).
- Docker Engine and Docker Compose v2.
- Your user must have permission to run Docker.
- `xauth` installed on the host.
- Approximately 12 GB of free disk space recommended for Docker's data directory.

Optional: NVIDIA Container Toolkit for NVIDIA rendering.

No ROS 2 installation on the host is required; ROS 2 runs inside the Docker container.

If Docker's data directory is located on a small partition, read [docs/DOCKER_DATA_ROOT.md](docs/DOCKER_DATA_ROOT.md) before building.

## Installation

Clone the repository:

```bash
git clone https://github.com/kgkatzi/ros2-lidar-obstacle-avoidance.git
cd ros2-lidar-obstacle-avoidance
```

Prepare the host environment:

```bash
./scripts/host_preflight.sh
./scripts/host_setup.sh
```

Build and start the development container:

```bash
docker compose build
docker compose up -d
```

Build the ROS 2 workspace:

```bash
./scripts/ros_exec.sh scripts/build.sh
```

The `host_setup.sh` script automatically detects the available rendering mode: Intel/AMD, NVIDIA, or software rendering.

After a new login or reboot, refresh the X11 cookie:

```bash
./scripts/host_setup.sh --refresh-x11
```

## Running the Simulation

### Lightweight Simulator

Recommended first run:

```bash
./scripts/ros_exec.sh scripts/run_lite.sh
```

This starts the lightweight simulator, obstacle avoidance controller, and RViz2.

### Gazebo Fortress

```bash
./scripts/ros_exec.sh scripts/run_gazebo.sh
```

For headless execution:

```bash
./scripts/ros_exec.sh scripts/run_gazebo.sh gui:=false rviz:=false
```

The robot starts at approximately `(-4, -1)`, facing an obstacle.

The controller should slow down as it approaches the obstacle, stop, turn, and resume forward movement when the path is clear.

Stop the simulation with `Ctrl+C`.

## Monitoring

Check the running system:

```bash
./scripts/ros_exec.sh scripts/check_system.sh
```

Monitor the controller state:

```bash
./scripts/ros_exec.sh ros2 topic echo /obstacle_avoidance/status --field state_name
```

List controller parameters:

```bash
./scripts/ros_exec.sh ros2 param list /obstacle_avoidance
```

## Running Tests

Run the complete ROS 2 test suite:

```bash
./scripts/ros_exec.sh scripts/run_tests.sh
```

Run tests for a specific package:

```bash
./scripts/ros_exec.sh scripts/run_tests.sh --packages-select ar_controller
```

Run the ROS-independent test suite:

```bash
./tools/run_core_tests.sh
```

The test suites cover:

| Package | Coverage |
|---|---|
| `ar_controller` | Obstacle detection, invalid sensor data, turning logic, hysteresis, safe stops, timeouts, parameter validation, and controller node behavior |
| `ar_sim_lite` | Ray casting, robot kinematics, and closed-loop simulation |
| `ar_bringup` | Consistency between SDF, URDF, bridge configurations, and simulation settings |

## ROS 2 Interfaces

| Topic | Message Type | Purpose |
|---|---|---|
| `/scan` | `sensor_msgs/msg/LaserScan` | LiDAR measurements |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Robot velocity commands |
| `/obstacle_avoidance/status` | `ar_interfaces/msg/ControllerStatus` | Controller state |
| `/odom` | `nav_msgs/msg/Odometry` | Robot odometry |
| `/tf` | `tf2_msgs/msg/TFMessage` | Coordinate transforms |

Frames:

```text
odom
 └── base_link
      ├── left_wheel_link
      ├── right_wheel_link
      └── lidar_link
```

## Limitations

- Reactive local obstacle avoidance only; no mapping, localization, or global path planning.
- Single-plane 2D LiDAR; obstacles outside its sensing plane may not be detected.
- Static obstacles are used in the predefined simulation environment.
- Narrow passages may cause continuous turning.
- The lightweight simulator uses a kinematic model rather than a physics engine.
- Controller parameters were tuned primarily using the lightweight simulation.
- URDF and SDF robot descriptions are maintained separately and checked for consistency through tests.

## Future Improvements

- Nav2 integration.
- SLAM Toolbox integration.
- Dynamic obstacle handling.
- Velocity smoothing and trajectory scoring.
- Lifecycle-managed controller.
- Single-source robot description using Xacro.
- GitHub Actions CI pipeline.
- Diagnostics and rosbag2 recording.
- Migration to newer ROS 2 and Gazebo versions.