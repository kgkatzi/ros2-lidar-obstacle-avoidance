// Lightweight 2D simulator node ("lite sim"): a differential-drive robot with a 2D LiDAR in a
// polygon-free analytic world (see world_model.hpp). It exposes the SAME ROS interface as the Gazebo
// setup (scan, cmd_vel, odom, /tf odom->base_link, joint_states), so the controller cannot tell them
// apart. It exists for headless CI, for machines where Gazebo rendering does not work, and for
// fast closed-loop integration tests. It is NOT a physics engine.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

#include "ar_sim_lite/world_model.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/int32.hpp"
#include "tf2_msgs/msg/tf_message.hpp"

namespace ar_sim_lite
{

class LiteSimNode : public rclcpp::Node
{
public:
  LiteSimNode()
  : rclcpp::Node("lite_sim")
  {
    // ---- world ----
    const auto arena = param_vec("arena", {-5.0, -5.0, 5.0, 5.0});
    const auto circles_flat = param_vec("circles", {});
    const auto boxes_flat = param_vec("boxes", {});
    if (arena.size() != 4) {throw std::runtime_error("arena must be [xmin, ymin, xmax, ymax]");}
    if (circles_flat.size() % 3 != 0) {throw std::runtime_error("circles must be [x, y, r, ...]");}
    if (boxes_flat.size() % 4 != 0) {
      throw std::runtime_error("boxes must be [xmin, ymin, xmax, ymax, ...]");
    }
    std::vector<Circle> circles;
    for (std::size_t i = 0; i < circles_flat.size(); i += 3) {
      circles.push_back({circles_flat[i], circles_flat[i + 1], circles_flat[i + 2]});
    }
    std::vector<Box> boxes;
    for (std::size_t i = 0; i < boxes_flat.size(); i += 4) {
      boxes.push_back({boxes_flat[i], boxes_flat[i + 1], boxes_flat[i + 2], boxes_flat[i + 3]});
    }
    world_ = std::make_unique<World>(Box{arena[0], arena[1], arena[2], arena[3]}, circles, boxes);

    // ---- robot ----
    const auto start = param_vec("initial_pose", {0.0, 0.0, 0.0});
    if (start.size() != 3) {throw std::runtime_error("initial_pose must be [x, y, yaw]");}
    start_ = Pose2D{start[0], start[1], start[2]};
    pose_ = start_;
    robot_radius_ = declare_parameter<double>("robot_radius", 0.25);
    wheel_radius_ = declare_parameter<double>("wheel_radius", 0.08);
    wheel_separation_ = declare_parameter<double>("wheel_separation", 0.32);
    max_lin_acc_ = declare_parameter<double>("max_linear_accel", 1.0);
    max_ang_acc_ = declare_parameter<double>("max_angular_accel", 3.0);
    cmd_timeout_ = declare_parameter<double>("cmd_vel_timeout", 0.5);
    if (world_->clearance(pose_.x, pose_.y) < robot_radius_) {
      throw std::runtime_error("initial_pose collides with the world");
    }

    // ---- sensor ----
    scan_cfg_.samples = static_cast<std::size_t>(declare_parameter<int>("scan_samples", 360));
    scan_cfg_.range_min = declare_parameter<double>("scan_range_min", 0.12);
    scan_cfg_.range_max = declare_parameter<double>("scan_range_max", 10.0);
    scan_cfg_.noise_stddev = declare_parameter<double>("scan_noise_stddev", 0.0);
    scan_cfg_.dropout_probability = declare_parameter<double>("scan_dropout_probability", 0.0);
    if (scan_cfg_.samples < 2) {throw std::runtime_error("scan_samples must be >= 2");}
    const double scan_rate = declare_parameter<double>("scan_rate_hz", 10.0);
    const double physics_rate = declare_parameter<double>("physics_rate_hz", 50.0);
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    lidar_frame_ = declare_parameter<std::string>("lidar_frame", "lidar_link");
    rng_.seed(static_cast<unsigned>(declare_parameter<int>("random_seed", 1)));
    if (scan_rate <= 0.0 || physics_rate <= 0.0) {throw std::runtime_error("rates must be > 0");}
    scan_period_ = 1.0 / scan_rate;

    // ---- interfaces ----
    cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", 10, [this](geometry_msgs::msg::Twist::ConstSharedPtr m) {
        cmd_v_ = m->linear.x;
        cmd_w_ = m->angular.z;
        last_cmd_time_ = now();
        have_cmd_ = true;
      });
    scan_pub_ = create_publisher<sensor_msgs::msg::LaserScan>("scan", 10);
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("odom", 10);
    tf_pub_ = create_publisher<tf2_msgs::msg::TFMessage>("/tf", rclcpp::QoS(100));
    joint_pub_ = create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);
    collisions_pub_ = create_publisher<std_msgs::msg::Int32>("~/collisions", 10);

    last_step_ = now();
    physics_timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / physics_rate), [this]() {step();});
    scan_timer_ = create_wall_timer(
      std::chrono::duration<double>(scan_period_), [this]() {publish_scan();});

    RCLCPP_INFO(
      get_logger(), "lite_sim started: %zu circles, %zu boxes, start (%.2f, %.2f, %.2f)",
      circles.size(), boxes.size(), pose_.x, pose_.y, pose_.yaw);
  }

private:
  std::vector<double> param_vec(const std::string & name, std::vector<double> def)
  {
    return declare_parameter<std::vector<double>>(name, def);
  }

  void step()
  {
    const rclcpp::Time t = now();
    const double dt = std::min(std::max((t - last_step_).seconds(), 0.0), 0.1);
    last_step_ = t;

    double target_v = cmd_v_;
    double target_w = cmd_w_;
    if (!have_cmd_ || (t - last_cmd_time_).seconds() > cmd_timeout_) {
      target_v = 0.0;  // watchdog: no fresh command -> stop
      target_w = 0.0;
    }
    v_ = slew(v_, target_v, max_lin_acc_ * dt);
    w_ = slew(w_, target_w, max_ang_acc_ * dt);

    const Pose2D next = integrate_unicycle(pose_, v_, w_, dt);
    if (world_->clearance(next.x, next.y) < robot_radius_) {
      ++collisions_;
      pose_.yaw = next.yaw;  // the wall blocks translation, rotation is still allowed
      v_ = 0.0;
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "COLLISION with the world (count=%d)", collisions_);
    } else {
      pose_ = next;
    }
    wheel_left_ += (v_ - w_ * wheel_separation_ / 2.0) / wheel_radius_ * dt;
    wheel_right_ += (v_ + w_ * wheel_separation_ / 2.0) / wheel_radius_ * dt;

    publish_state(t);
  }

  void publish_state(const rclcpp::Time & t)
  {
    // Odometry frame = robot start pose (like Gazebo's DiffDrive); the world pose stays hidden.
    const double dx = pose_.x - start_.x;
    const double dy = pose_.y - start_.y;
    const double c = std::cos(start_.yaw);
    const double s = std::sin(start_.yaw);
    const double ox = c * dx + s * dy;
    const double oy = -s * dx + c * dy;
    const double oyaw = std::atan2(std::sin(pose_.yaw - start_.yaw), std::cos(pose_.yaw - start_.yaw));
    const double qz = std::sin(oyaw / 2.0);
    const double qw = std::cos(oyaw / 2.0);

    nav_msgs::msg::Odometry odom;
    odom.header.stamp = t;
    odom.header.frame_id = odom_frame_;
    odom.child_frame_id = base_frame_;
    odom.pose.pose.position.x = ox;
    odom.pose.pose.position.y = oy;
    odom.pose.pose.orientation.z = qz;
    odom.pose.pose.orientation.w = qw;
    odom.twist.twist.linear.x = v_;
    odom.twist.twist.angular.z = w_;
    odom_pub_->publish(odom);

    tf2_msgs::msg::TFMessage tf;
    geometry_msgs::msg::TransformStamped tr;
    tr.header.stamp = t;
    tr.header.frame_id = odom_frame_;
    tr.child_frame_id = base_frame_;
    tr.transform.translation.x = ox;
    tr.transform.translation.y = oy;
    tr.transform.rotation.z = qz;
    tr.transform.rotation.w = qw;
    tf.transforms.push_back(tr);
    tf_pub_->publish(tf);

    sensor_msgs::msg::JointState js;
    js.header.stamp = t;
    js.name = {"left_wheel_joint", "right_wheel_joint"};
    js.position = {wheel_left_, wheel_right_};
    js.velocity = {
      (v_ - w_ * wheel_separation_ / 2.0) / wheel_radius_,
      (v_ + w_ * wheel_separation_ / 2.0) / wheel_radius_};
    joint_pub_->publish(js);
  }

  void publish_scan()
  {
    sensor_msgs::msg::LaserScan msg;
    msg.header.stamp = now();
    msg.header.frame_id = lidar_frame_;
    msg.angle_min = static_cast<float>(scan_cfg_.angle_min);
    msg.angle_max = static_cast<float>(scan_cfg_.angle_max);
    msg.angle_increment = static_cast<float>(
      (scan_cfg_.angle_max - scan_cfg_.angle_min) / static_cast<double>(scan_cfg_.samples - 1));
    msg.time_increment = 0.0F;
    msg.scan_time = static_cast<float>(scan_period_);
    msg.range_min = static_cast<float>(scan_cfg_.range_min);
    msg.range_max = static_cast<float>(scan_cfg_.range_max);
    msg.ranges = simulate_scan(*world_, pose_, scan_cfg_, rng_);
    scan_pub_->publish(msg);

    std_msgs::msg::Int32 collisions;
    collisions.data = collisions_;
    collisions_pub_->publish(collisions);
  }

  std::unique_ptr<World> world_;
  Pose2D start_, pose_;
  ScanConfig scan_cfg_;
  std::mt19937 rng_;
  double robot_radius_{0.25}, wheel_radius_{0.08}, wheel_separation_{0.32};
  double max_lin_acc_{1.0}, max_ang_acc_{3.0}, cmd_timeout_{0.5}, scan_period_{0.1};
  double cmd_v_{0.0}, cmd_w_{0.0}, v_{0.0}, w_{0.0};
  double wheel_left_{0.0}, wheel_right_{0.0};
  int collisions_{0};
  bool have_cmd_{false};
  std::string odom_frame_, base_frame_, lidar_frame_;
  rclcpp::Time last_cmd_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_step_{0, 0, RCL_ROS_TIME};

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr tf_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr collisions_pub_;
  rclcpp::TimerBase::SharedPtr physics_timer_, scan_timer_;
};

}  // namespace ar_sim_lite

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int code = 0;
  try {
    rclcpp::spin(std::make_shared<ar_sim_lite::LiteSimNode>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("lite_sim"), "Fatal: %s", e.what());
    code = 1;
  }
  rclcpp::shutdown();
  return code;
}
