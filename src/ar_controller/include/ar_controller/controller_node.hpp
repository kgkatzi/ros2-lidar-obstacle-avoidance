// ROS 2 wrapper around ar_controller::ObstacleAvoider.
//   subscribes: scan        (sensor_msgs/msg/LaserScan)           SensorDataQoS
//   publishes : cmd_vel     (geometry_msgs/msg/Twist)             reliable, depth 10
//               ~/status    (ar_interfaces/msg/ControllerStatus)  reliable, depth 10
// The control loop runs on a timer (ROS clock, so it follows /clock when use_sim_time is true) and
// publishes a command every cycle, including explicit zero commands when the sensor data is missing.
#ifndef AR_CONTROLLER__CONTROLLER_NODE_HPP_
#define AR_CONTROLLER__CONTROLLER_NODE_HPP_

#include <mutex>
#include <vector>

#include "ar_controller/avoidance_logic.hpp"
#include "ar_interfaces/msg/controller_status.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

namespace ar_controller
{

class ObstacleAvoidanceNode : public rclcpp::Node
{
public:
  explicit ObstacleAvoidanceNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  /// Publish one zero Twist immediately (used on shutdown).
  void publish_safe_stop();

private:
  void on_scan(sensor_msgs::msg::LaserScan::ConstSharedPtr msg);
  void on_timer();
  rcl_interfaces::msg::SetParametersResult on_parameters(
    const std::vector<rclcpp::Parameter> & parameters);

  std::mutex mutex_;  // protects avoider_, scan_, has_scan_, last_scan_time_, last_state_
  ObstacleAvoider avoider_;
  ScanData scan_;
  bool has_scan_{false};
  rclcpp::Time last_scan_time_{0, 0, RCL_ROS_TIME};
  State last_state_{State::NO_DATA};
  bool first_cycle_{true};

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<ar_interfaces::msg::ControllerStatus>::SharedPtr status_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;
};

}  // namespace ar_controller

#endif  // AR_CONTROLLER__CONTROLLER_NODE_HPP_
