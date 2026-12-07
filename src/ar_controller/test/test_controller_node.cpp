// ROS 2 level tests: the real node, real topics (DDS), a helper node playing the sensor + the robot.
#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <thread>
#include <vector>

#include "ar_controller/controller_node.hpp"
#include "ar_interfaces/msg/controller_status.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

using namespace std::chrono_literals;
using ar_interfaces::msg::ControllerStatus;
using geometry_msgs::msg::Twist;
using sensor_msgs::msg::LaserScan;

namespace
{
constexpr double kPi = 3.14159265358979323846;

// Initialise / shut down rclcpp once for the whole test binary (gtest_main provides main()).
class RclcppEnvironment : public ::testing::Environment
{
public:
  void SetUp() override {rclcpp::init(0, nullptr);}
  void TearDown() override {rclcpp::shutdown();}
};
[[maybe_unused]] const auto * const kEnv =
  ::testing::AddGlobalTestEnvironment(new RclcppEnvironment());

LaserScan make_scan(rclcpp::Time stamp, float front = std::numeric_limits<float>::infinity())
{
  LaserScan s;
  s.header.stamp = stamp;
  s.header.frame_id = "lidar_link";
  s.angle_min = static_cast<float>(-kPi);
  s.angle_increment = static_cast<float>(2.0 * kPi / 360.0);
  s.angle_max = static_cast<float>(kPi - s.angle_increment);
  s.range_min = 0.12F;
  s.range_max = 10.0F;
  s.ranges.assign(360, std::numeric_limits<float>::infinity());
  for (int i = 170; i <= 190; ++i) {s.ranges[static_cast<std::size_t>(i)] = front;}  // +-10 deg
  return s;
}
}  // namespace

class NodeTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::NodeOptions options;
    options.parameter_overrides({{"control_rate_hz", 50.0}});
    node_ = std::make_shared<ar_controller::ObstacleAvoidanceNode>(options);
    helper_ = rclcpp::Node::make_shared("test_helper");

    scan_pub_ = helper_->create_publisher<LaserScan>("scan", rclcpp::SensorDataQoS());
    cmd_sub_ = helper_->create_subscription<Twist>(
      "cmd_vel", 10, [this](Twist::ConstSharedPtr m) {cmds_.push_back(*m);});
    status_sub_ = helper_->create_subscription<ControllerStatus>(
      "obstacle_avoidance/status", 10,
      [this](ControllerStatus::ConstSharedPtr m) {statuses_.push_back(*m);});

    executor_.add_node(node_);
    executor_.add_node(helper_);

    // Wait until DDS discovery connected everything (bounded, fails the test if it never does).
    ASSERT_TRUE(spin_until(
        [this]() {
          return scan_pub_->get_subscription_count() > 0 && node_->count_subscribers("cmd_vel") > 0;
        }, 5s)) << "DDS discovery did not complete";
    cmds_.clear();
    statuses_.clear();
  }

  void TearDown() override
  {
    executor_.remove_node(node_);
    executor_.remove_node(helper_);
  }

  bool spin_until(const std::function<bool()> & predicate, std::chrono::milliseconds timeout)
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      executor_.spin_some(10ms);
      if (predicate()) {return true;}
      std::this_thread::sleep_for(2ms);
    }
    return predicate();
  }

  // Spin for `duration`; if `front` is set, publish a scan (10 Hz) with that front distance.
  void run_for(std::chrono::milliseconds duration, const float * front)
  {
    const auto end = std::chrono::steady_clock::now() + duration;
    auto next_scan = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() < end) {
      if (front != nullptr && std::chrono::steady_clock::now() >= next_scan) {
        scan_pub_->publish(make_scan(helper_->now(), *front));
        next_scan += 100ms;
      }
      executor_.spin_some(5ms);
      std::this_thread::sleep_for(2ms);
    }
  }

  std::shared_ptr<ar_controller::ObstacleAvoidanceNode> node_;
  rclcpp::Node::SharedPtr helper_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Publisher<LaserScan>::SharedPtr scan_pub_;
  rclcpp::Subscription<Twist>::SharedPtr cmd_sub_;
  rclcpp::Subscription<ControllerStatus>::SharedPtr status_sub_;
  std::vector<Twist> cmds_;
  std::vector<ControllerStatus> statuses_;
};

TEST_F(NodeTest, WithoutAnyScanItPublishesZeroVelocityAndNoDataStatus)
{
  run_for(600ms, nullptr);
  ASSERT_GT(cmds_.size(), 5U) << "controller must keep publishing commands";
  for (const auto & c : cmds_) {
    EXPECT_DOUBLE_EQ(c.linear.x, 0.0);
    EXPECT_DOUBLE_EQ(c.angular.z, 0.0);
  }
  ASSERT_FALSE(statuses_.empty());
  EXPECT_EQ(statuses_.back().state, ControllerStatus::STATE_NO_DATA);
  EXPECT_FLOAT_EQ(statuses_.back().scan_age, -1.0F);
}

TEST_F(NodeTest, ClearPathDrivesForwardWithinLimits)
{
  const float clear = std::numeric_limits<float>::infinity();
  run_for(800ms, &clear);
  ASSERT_FALSE(cmds_.empty());
  const auto & c = cmds_.back();
  EXPECT_GT(c.linear.x, 0.0);
  EXPECT_LE(c.linear.x, 0.30 + 1e-9);
  EXPECT_DOUBLE_EQ(c.angular.z, 0.0);
  EXPECT_EQ(statuses_.back().state, ControllerStatus::STATE_CRUISING);
  EXPECT_EQ(statuses_.back().state_name, "CRUISING");
}

TEST_F(NodeTest, ObstacleAheadStopsAndTurns)
{
  const float close = 0.40F;
  run_for(800ms, &close);
  ASSERT_FALSE(cmds_.empty());
  const auto & c = cmds_.back();
  EXPECT_DOUBLE_EQ(c.linear.x, 0.0);
  EXPECT_NEAR(std::fabs(c.angular.z), 0.80, 1e-9);
  EXPECT_EQ(statuses_.back().state, ControllerStatus::STATE_TURNING);
  EXPECT_NEAR(statuses_.back().front_distance, 0.40F, 1e-4F);
}

TEST_F(NodeTest, StopsWhenScansStopArriving)
{
  const float clear = std::numeric_limits<float>::infinity();
  run_for(500ms, &clear);
  ASSERT_GT(cmds_.back().linear.x, 0.0);

  run_for(1000ms, nullptr);  // sensor silence, longer than scan_timeout (0.5 s)
  EXPECT_DOUBLE_EQ(cmds_.back().linear.x, 0.0);
  EXPECT_DOUBLE_EQ(cmds_.back().angular.z, 0.0);
  EXPECT_EQ(statuses_.back().state, ControllerStatus::STATE_NO_DATA);
}

TEST_F(NodeTest, ParametersCanBeChangedAtRuntimeAndBadValuesAreRejected)
{
  // Valid change is accepted and takes effect.
  EXPECT_TRUE(node_->set_parameter(rclcpp::Parameter("linear_speed", 0.10)).successful);
  const float clear = std::numeric_limits<float>::infinity();
  run_for(500ms, &clear);
  EXPECT_LE(cmds_.back().linear.x, 0.10 + 1e-9);
  EXPECT_GT(cmds_.back().linear.x, 0.0);

  // slow_down_distance <= safe_distance is inconsistent -> rejected, old value kept.
  const auto bad = node_->set_parameter(rclcpp::Parameter("slow_down_distance", 0.30));
  EXPECT_FALSE(bad.successful);
  EXPECT_DOUBLE_EQ(node_->get_parameter("slow_down_distance").as_double(), 1.30);

  // Out of the declared range -> rejected.
  EXPECT_FALSE(node_->set_parameter(rclcpp::Parameter("linear_speed", 50.0)).successful);

  // Wrong type -> rejected.
  EXPECT_FALSE(node_->set_parameter(rclcpp::Parameter("safe_distance", 1)).successful);
}

TEST_F(NodeTest, PublishSafeStopSendsAZeroTwist)
{
  const float clear = std::numeric_limits<float>::infinity();
  run_for(500ms, &clear);
  ASSERT_GT(cmds_.back().linear.x, 0.0);
  cmds_.clear();
  node_->publish_safe_stop();
  // Commands that were already in flight may still arrive first; a zero Twist must show up.
  const auto has_zero = [this]() {
      for (const auto & c : cmds_) {
        if (c.linear.x == 0.0 && c.angular.z == 0.0) {return true;}
      }
      return false;
    };
  EXPECT_TRUE(spin_until(has_zero, 1s));
}
