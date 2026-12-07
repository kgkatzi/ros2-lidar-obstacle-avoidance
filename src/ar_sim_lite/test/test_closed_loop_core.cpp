// Closed-loop test WITHOUT ROS: real ray casting -> real controller logic -> real kinematics.
// Scan generation (10 Hz), control (20 Hz) and physics (100 Hz) run at different rates, the
// actuator has acceleration limits, and the scan can be noisy / drop beams / disappear.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <random>

#include "ar_controller/avoidance_logic.hpp"
#include "ar_sim_lite/world_model.hpp"

using ar_controller::ControllerParams;
using ar_controller::ObstacleAvoider;
using ar_controller::ScanData;
using ar_controller::State;
using ar_sim_lite::Box;
using ar_sim_lite::Circle;
using ar_sim_lite::Pose2D;
using ar_sim_lite::ScanConfig;
using ar_sim_lite::World;

namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kRobotRadius = 0.25;

// Must match src/ar_sim_lite/config/lite_sim.yaml and src/ar_bringup/worlds/obstacle_world.sdf
// (checked by src/ar_bringup/test/test_world_consistency.py).
World default_world()
{
  return World(
    Box{-5.0, -5.0, 5.0, 5.0},
    {Circle{3.0, -2.5, 0.5}, Circle{-3.5, 2.5, 0.4}, Circle{0.0, -0.5, 0.35}},
    {Box{1.5, 1.0, 2.5, 2.0}, Box{-2.4, -2.0, -1.6, 0.0}, Box{-1.5, 3.35, 1.5, 3.65}});
}

struct Options
{
  double duration{120.0};
  double scan_outage_start{-1.0};  // < 0: never
  ScanConfig scan{};
  unsigned seed{1};
  double max_linear_accel{1.0};
  double max_angular_accel{3.0};
};

struct Result
{
  double path_length{0.0};
  double min_clearance{std::numeric_limits<double>::infinity()};
  int collisions{0};
  std::map<State, int> state_cycles;
  int cycles(State st) const
  {
    const auto it = state_cycles.find(st);
    return it == state_cycles.end() ? 0 : it->second;
  }
  double last_state_change_to_no_data{-1.0};
  double speed_after_outage{0.0};
  double outage_pose_drift{0.0};
  Pose2D final_pose;
  double first_no_data_time_after_start{-1.0};
};

Result run(const World & world, Pose2D pose, const Options & opt, ControllerParams params = ControllerParams())
{
  ObstacleAvoider avoider(params);
  std::mt19937 rng(opt.seed);
  Result res;

  const double dt = 0.01;
  double v = 0.0;
  double w = 0.0;
  double v_cmd = 0.0;
  double w_cmd = 0.0;
  ScanData scan;
  double scan_time = -1.0;
  bool have_scan = false;
  Pose2D outage_pose;
  bool outage_recorded = false;

  for (int step = 0; step * dt < opt.duration; ++step) {
    const double t = step * dt;
    const bool outage = opt.scan_outage_start >= 0.0 && t >= opt.scan_outage_start;

    if (step % 10 == 0 && !outage) {  // 10 Hz scan
      scan.angle_min = opt.scan.angle_min;
      scan.angle_increment = (opt.scan.angle_max - opt.scan.angle_min) /
        static_cast<double>(opt.scan.samples - 1);
      scan.range_min = opt.scan.range_min;
      scan.range_max = opt.scan.range_max;
      scan.ranges = ar_sim_lite::simulate_scan(world, pose, opt.scan, rng);
      scan_time = t;
      have_scan = true;
    }
    if (step % 5 == 0) {  // 20 Hz controller
      const double age = have_scan ? t - scan_time : std::numeric_limits<double>::infinity();
      const auto d = avoider.update(have_scan ? &scan : nullptr, age, t);
      v_cmd = d.linear;
      w_cmd = d.angular;
      res.state_cycles[d.state]++;
      if (d.state == State::NO_DATA && t > 1.0 && res.first_no_data_time_after_start < 0.0) {
        res.first_no_data_time_after_start = t;
      }
    }

    // Actuator model with acceleration limits (like Gazebo's DiffDrive limits).
    v = ar_sim_lite::slew(v, v_cmd, opt.max_linear_accel * dt);
    w = ar_sim_lite::slew(w, w_cmd, opt.max_angular_accel * dt);

    const Pose2D next = ar_sim_lite::integrate_unicycle(pose, v, w, dt);
    if (world.clearance(next.x, next.y) < kRobotRadius) {
      ++res.collisions;
      pose.yaw = next.yaw;  // wall stops translation
      v = 0.0;
    } else {
      res.path_length += std::hypot(next.x - pose.x, next.y - pose.y);
      pose = next;
    }
    res.min_clearance = std::min(res.min_clearance, world.clearance(pose.x, pose.y));

    if (outage && !outage_recorded && t >= opt.scan_outage_start + 1.5) {
      outage_pose = pose;
      outage_recorded = true;
    }
    if (outage && t >= opt.scan_outage_start + 1.5) {
      res.speed_after_outage = std::max(res.speed_after_outage, std::fabs(v) + std::fabs(w));
      res.outage_pose_drift = std::hypot(pose.x - outage_pose.x, pose.y - outage_pose.y);
    }
  }
  res.final_pose = pose;
  return res;
}
}  // namespace

TEST(ClosedLoop, DefaultWorldNoCollisionsAndKeepsExploring)
{
  const Result r = run(default_world(), Pose2D{-4.0, -1.0, 0.0}, Options());
  EXPECT_EQ(r.collisions, 0);
  EXPECT_GT(r.min_clearance, kRobotRadius + 0.05);
  EXPECT_GT(r.path_length, 20.0) << "robot should keep driving, not get stuck";
  EXPECT_GT(r.cycles(State::TURNING), 0) << "avoidance never triggered";
  EXPECT_GT(r.cycles(State::CRUISING), 0);
  EXPECT_EQ(r.cycles(State::NO_DATA), 0);
  EXPECT_EQ(r.cycles(State::BLOCKED), 0);
}

TEST(ClosedLoop, NoisyScansWithDroppedBeams)
{
  for (unsigned seed = 1; seed <= 5; ++seed) {
    Options opt;
    opt.seed = seed;
    opt.duration = 90.0;
    opt.scan.noise_stddev = 0.01;
    opt.scan.dropout_probability = 0.05;
    const Result r = run(default_world(), Pose2D{-4.0, -1.0, 0.0}, opt);
    EXPECT_EQ(r.collisions, 0) << "seed " << seed;
    EXPECT_GT(r.min_clearance, kRobotRadius + 0.03) << "seed " << seed;
    EXPECT_GT(r.path_length, 10.0) << "seed " << seed;
    EXPECT_EQ(r.cycles(State::INVALID_DATA), 0) << "5% dropout must not trigger a stop";
  }
}

TEST(ClosedLoop, ManyStartPosesAndHeadings)
{
  const World world = default_world();
  int runs = 0;
  for (double x : {-4.0, -1.0, 4.0}) {
    for (double y : {-4.0, 0.5, 4.0}) {
      for (double yaw : {0.0, kPi / 2.0, kPi, -kPi / 2.0, 0.7}) {
        if (world.clearance(x, y) < kRobotRadius + 0.1) {continue;}
        Options opt;
        opt.duration = 60.0;
        opt.seed = static_cast<unsigned>(10 + runs);
        opt.scan.noise_stddev = 0.005;
        const Result r = run(world, Pose2D{x, y, yaw}, opt);
        EXPECT_EQ(r.collisions, 0) << "start " << x << "," << y << "," << yaw;
        EXPECT_GT(r.path_length, 3.0) << "start " << x << "," << y << "," << yaw;
        ++runs;
      }
    }
  }
  EXPECT_GT(runs, 20);
}

TEST(ClosedLoop, SensorOutageStopsTheRobotAndKeepsItStopped)
{
  Options opt;
  opt.duration = 40.0;
  opt.scan_outage_start = 15.0;
  const Result r = run(default_world(), Pose2D{-4.0, -1.0, 0.0}, opt);
  EXPECT_EQ(r.collisions, 0);
  EXPECT_GT(r.cycles(State::NO_DATA), 0);
  EXPECT_LT(r.speed_after_outage, 1e-6) << "robot must be fully stopped 1.5 s after the outage began";
  EXPECT_LT(r.outage_pose_drift, 1e-6);
}

TEST(ClosedLoop, EnclosedRobotEndsBlockedWithoutMoving)
{
  // 1.2 m x 1.2 m cell: nothing is ever "free", the robot must stop and report BLOCKED.
  const World cell(Box{-0.6, -0.6, 0.6, 0.6}, {}, {});
  Options opt;
  opt.duration = 30.0;
  const Result r = run(cell, Pose2D{0.0, 0.0, 0.0}, opt);
  EXPECT_EQ(r.collisions, 0);
  EXPECT_GT(r.cycles(State::BLOCKED), 0);
  EXPECT_LT(r.path_length, 0.05);
}
