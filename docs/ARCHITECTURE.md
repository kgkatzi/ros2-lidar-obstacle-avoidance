# Architecture

## Goals and design rules

1. **The controller knows nothing about the simulator.** It consumes `sensor_msgs/LaserScan`,
   produces `geometry_msgs/Twist`. Gazebo, the lite simulator, or a real robot are interchangeable.
2. **Decision logic is plain C++ without ROS** (`ar_controller_core`), so it is unit-testable and
   deterministic. The ROS node (`ObstacleAvoidanceNode`) is a thin adapter.
3. **Fail safe.** Missing/stale/garbage sensor data results in an *explicit* zero command, every cycle.
4. **No hard-coded tuning.** Every threshold is a ROS parameter, validated, with documented ranges.

## Packages

| Package | Type | Responsibility |
|---|---|---|
| `ar_interfaces` | ament_cmake (msgs) | `ControllerStatus.msg` - typed controller telemetry |
| `ar_controller` | ament_cmake (C++) | `ar_controller_core` (pure logic) + `obstacle_avoidance_node` + params + launch |
| `ar_sim_lite` | ament_cmake (C++) | `world_model` (ray casting, kinematics) + `lite_sim_node`: Gazebo-free simulator with the same ROS interface |
| `ar_bringup` | ament_cmake | URDF, Gazebo world (SDF), `ros_gz_bridge` configs, RViz config, launch files, integration/consistency tests |

## Runtime graph

```
                      Gazebo Fortress                                   ROS 2
 ┌────────────────────────────────────────────┐          ┌──────────────────────────────────────────────┐
 │ world "ar_world"                           │          │                                              │
 │  gpu_lidar sensor ──/scan──────────────────┼─sensor_──┼─► /scan ──────► obstacle_avoidance (C++)     │
 │  DiffDrive plugin ──/model/ar_robot/odometry┼─bridge──┼─► /odom                │        │            │
 │                  ──/model/ar_robot/tf──────┼          ┼─► /tf (odom→base_link) │        │            │
 │  JointStatePublisher ─/world/.../joint_state┼          ┼─► /joint_states        │        ▼            │
 │  DiffDrive plugin ◄─/model/ar_robot/cmd_vel─┼◄command_─┼◄─ /cmd_vel ◄───────────┘   ~/status         │
 │                                            │ _bridge  │                       (ControllerStatus)     │
 │  /clock ───────────────────────────────────┼──────────┼─► /clock (use_sim_time)                      │
 └────────────────────────────────────────────┘          │                                              │
                                                         │ robot_state_publisher ─► /tf (base_link→…)   │
                                                         │ RViz2 (displays /scan /odom /tf RobotModel)  │
                                                         └──────────────────────────────────────────────┘
 Without Gazebo, `lite_sim` replaces the left half and publishes the same topics directly.
```

The two `ros_gz_bridge` processes are deliberate: sensing (`sensor_bridge`) and actuation
(`command_bridge`) are separate, so killing the sensing path demonstrates the safe-stop behaviour
while the stop command can still reach the robot.

## Topics

| Topic | Type | Direction | QoS | Notes |
|---|---|---|---|---|
| `/scan` | `sensor_msgs/msg/LaserScan` | sim → controller, RViz | sim: reliable(10); controller subscribes `SensorDataQoS` (best effort, compatible) | 360 beams, 0.12-10 m, `frame_id=lidar_link`. Gazebo conventions: `+inf` nothing in range, `-inf` closer than `range_min` |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | controller → sim | reliable(10) | only `linear.x` and `angular.z` used |
| `/obstacle_avoidance/status` | `ar_interfaces/msg/ControllerStatus` | controller → anyone | reliable(10) | state, distances, scan age, commanded velocities |
| `/odom` | `nav_msgs/msg/Odometry` | sim → RViz | reliable(10) | frame `odom`, child `base_link`, origin = start pose |
| `/tf` | `tf2_msgs/msg/TFMessage` | sim, robot_state_publisher | reliable(10/100) | see frames |
| `/joint_states` | `sensor_msgs/msg/JointState` | sim → robot_state_publisher | reliable(10) | `left_wheel_joint`, `right_wheel_joint` |
| `/clock` | `rosgraph_msgs/msg/Clock` | Gazebo → all (Gazebo mode) | reliable | nodes run with `use_sim_time:=true` |
| `/lite_sim/collisions` | `std_msgs/msg/Int32` | lite_sim → tests | reliable(10) | collision counter (lite sim only) |

Why `Twist` and not `TwistStamped`: Humble's Gazebo `DiffDrive` bridge path uses `Twist`. A status
topic uses a **typed** message rather than a `String` so that tooling and tests can use fields.

## TF frames

```
odom ──(sim: DiffDrive / lite_sim)──► base_link ──(robot_state_publisher)──┬─► left_wheel_link   (joint_states)
                                                                           ├─► right_wheel_link  (joint_states)
                                                                           └─► lidar_link  (fixed, z = +0.095 m)
```

* `odom` is the fixed frame. There is **no `map` frame**: the project has no localisation or mapping,
  and a fake static `map → odom` would be dishonest.
* The odometry origin is the robot's start pose in both simulators.
* Gazebo mode additionally publishes an identity alias `lidar_link → ar_robot/base_link/lidar`
  (see `sim_gazebo.launch.py`), only a safety net in case the scan carries Gazebo's default frame name.

## The controller

### State machine

```
            front obstacle ≤ safe_distance
            or anything < emergency_distance (forward half-plane)
 CRUISING ─────────────────────────────────────────► TURNING ──(clear: front > safe+margin
    ▲                                                   │           and nearest ≥ emergency+margin)──► CRUISING
    │                                                   │ turn_timeout (full rotation, nothing free)
    │                                                   ▼
    └──────────────(path clear)──────────────────── BLOCKED ──(blocked_retry_period)──► TURNING (opposite way)

 any state ──(no scan / stale / malformed / too few valid beams)──► NO_DATA | INVALID_DATA   velocity = 0
                                                                   (recovers automatically when data is good)
```

### Perception (`analyze_scan`)

* **Front distance** = nearest obstacle inside the front sector (default ±35°) **and** inside the swept
  corridor (`|lateral offset| ≤ corridor_half_width`). The corridor test stops walls running alongside
  the robot from slowing it down.
* **Nearest distance** = nearest obstacle anywhere in the forward half-plane (±90°). Catches
  things beside the robot that the front sector ignores (`emergency_distance`).
* **Left/right clearance** = mean of capped ranges in the side sectors; the robot turns toward the
  freer side, or away from the nearest obstacle in an emergency.
* **Validity (REP-117)**: `NaN` → invalid; `+inf` → free; `-inf` → obstacle at distance 0; finite
  values outside `[max(range_min, min_detection_distance), range_max]` → invalid. If less than
  `min_valid_ratio` of the front sector is valid, the scan is not trusted (`INVALID_DATA`).

### Speed profile

`v = linear_speed · (min_speed_ratio + (1 − min_speed_ratio) · clamp((d − safe)/(slow − safe), 0, 1))`
for obstacle distance `d`; full speed with no obstacle; no creeping to zero before the turn threshold
(that is what `min_speed_ratio` is for). Output is always clamped to
`0 ≤ v ≤ linear_speed`, `|ω| ≤ angular_speed`, finite. Reverse motion is never commanded.

### ROS node details

* Control loop on a timer using the **node clock** (so it follows `/clock` with `use_sim_time`),
  publishing a command **every cycle**, including zeros.
* Scan age is measured on the same clock from the moment of reception; a negative age (time jumped
  backwards) counts as stale.
* Parameters are declared with ranges; changes at runtime are validated *as a set* (e.g.
  `slow_down_distance > safe_distance`); invalid changes are rejected with a reason.
  `control_rate_hz` is read-only.
* **Shutdown**: the node installs its own SIGINT/SIGTERM handler (rclcpp's default one shuts the
  context down before `main` can publish), leaves the spin loop, publishes a zero `Twist`, waits 100 ms, then
  shuts down. It is a plain node rather than a lifecycle node: it has no resources that need
  managed activation, and the explicit safe-stop gives the property that matters.

## Parameters

All in `src/ar_controller/config/controller.yaml` (node `obstacle_avoidance`). Values must be floats.

| Parameter | Default | Meaning |
|---|---|---|
| `control_rate_hz` | 20.0 | control loop rate (read-only) |
| `linear_speed` | 0.30 m/s | max forward speed |
| `angular_speed` | 0.80 rad/s | turn-in-place rate |
| `safe_distance` | 0.60 m | stop and turn when an obstacle in the corridor is closer |
| `slow_down_distance` | 1.30 m | start decelerating |
| `emergency_distance` | 0.32 m | no forward motion if anything in front half-plane is closer |
| `min_speed_ratio` | 0.25 | fraction of `linear_speed` kept while decelerating |
| `min_detection_distance` | 0.10 m | finite readings below this are ignored as noise |
| `front_half_angle_deg` | 35 | front sector half angle |
| `corridor_half_width` | 0.35 m | lateral half width of the "in the way" corridor |
| `side_sector_max_deg` | 100 | outer edge of the clearance sectors |
| `clearance_cap` | 3.0 m | cap for clearance averaging |
| `clear_margin` | 0.20 m | hysteresis before leaving TURNING |
| `min_valid_ratio` | 0.30 | min valid fraction of the front sector |
| `scan_timeout` | 0.50 s | stale-scan limit → NO_DATA |
| `turn_timeout` | 12.0 s | turning longer than this → BLOCKED (a full turn takes ~7.9 s at 0.8 rad/s) |
| `blocked_retry_period` | 5.0 s | retry interval while BLOCKED |

Robot geometry these defaults assume: circumscribed radius 0.25 m, lidar at the centre.
Rule of thumb: `emergency_distance` ≳ robot radius + margin; `safe_distance` ≳ stopping distance
`v²/2a` + `emergency_distance`.

## Robot model

Chassis 0.40 × 0.28 × 0.10 m, two 0.08 m-radius wheels 0.32 m apart (differential drive), rear
caster, `gpu_lidar` 360°/10 Hz/0.12-10 m at 0.175 m above ground (obstacles are 1 m tall). The URDF
(for TF/RViz) and the SDF (for Gazebo) are separate files; `test_world_consistency.py` cross-checks
names and dimensions.

## Test strategy

| Level | What | Where | Needs |
|---|---|---|---|
| Unit | avoidance logic: validity handling, hysteresis, safe stop, timeouts, limits (incl. 20 000 random scans) | `ar_controller/test/test_avoidance_logic.cpp` | gtest |
| Unit | ray casting, kinematics, scan conventions | `ar_sim_lite/test/test_world_model.cpp` | gtest |
| Closed loop (no ROS) | controller + world model: no collisions across many starts/seeds, noise/dropout, sensor outage, enclosed robot | `ar_sim_lite/test/test_closed_loop_core.cpp` | gtest |
| ROS node | real node over DDS: no-data stop, cruise, avoid, stale scan, runtime parameters, safe-stop | `ar_controller/test/test_controller_node.cpp` | ROS 2 |
| Static | YAML ↔ C++ params; SDF ↔ lite-sim YAML ↔ URDF ↔ bridges | `test_config_files.py`, `test_world_consistency.py` | python |
| Integration | real executables, closed loop for 40 s, collisions == 0, clean exit | `ar_bringup/test/test_closed_loop.py` (launch_testing) | ROS 2 |
| Manual | Gazebo behaviour, fault injection | README → *Manual verification* | Docker + display |

## Known limitations

See README → Limitations.
