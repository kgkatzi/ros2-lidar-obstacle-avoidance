#include "ar_controller/controller_node.hpp"

#include <chrono>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

namespace ar_controller
{

namespace
{
struct ParamSpec
{
  const char * name;
  double ControllerParams::* member;
  const char * description;
  double lo;
  double hi;
};

// Single source of truth for the tunable parameters: name, storage, documentation, hard range.
// Cross-parameter consistency (e.g. slow_down_distance > safe_distance) is checked by validate().
const ParamSpec kSpecs[] = {
  {"linear_speed", &ControllerParams::linear_speed, "Maximum forward speed [m/s]", 0.01, 2.0},
  {"angular_speed", &ControllerParams::angular_speed, "Turn-in-place yaw rate [rad/s]", 0.05, 3.0},
  {"safe_distance", &ControllerParams::safe_distance,
    "Obstacle in the corridor closer than this -> stop and turn [m]", 0.05, 5.0},
  {"slow_down_distance", &ControllerParams::slow_down_distance,
    "Start decelerating below this obstacle distance [m]", 0.1, 10.0},
  {"emergency_distance", &ControllerParams::emergency_distance,
    "Any obstacle in the forward half-plane closer than this -> no forward motion [m]", 0.02, 3.0},
  {"min_speed_ratio", &ControllerParams::min_speed_ratio,
    "Fraction of linear_speed kept while decelerating", 0.01, 1.0},
  {"min_detection_distance", &ControllerParams::min_detection_distance,
    "Finite readings below this are ignored as noise / self-hits [m]", 0.0, 1.0},
  {"front_half_angle_deg", &ControllerParams::front_half_angle_deg,
    "Half opening angle of the front sector [deg]", 5.0, 89.0},
  {"corridor_half_width", &ControllerParams::corridor_half_width,
    "Lateral half width of the swept corridor [m]", 0.05, 2.0},
  {"side_sector_max_deg", &ControllerParams::side_sector_max_deg,
    "Outer edge of the left/right clearance sectors [deg]", 10.0, 180.0},
  {"clearance_cap", &ControllerParams::clearance_cap,
    "Distances are capped to this value for side clearance [m]", 0.1, 20.0},
  {"clear_margin", &ControllerParams::clear_margin,
    "Extra free distance needed to stop turning (hysteresis) [m]", 0.0, 2.0},
  {"min_valid_ratio", &ControllerParams::min_valid_ratio,
    "Minimum fraction of valid beams in the front sector", 0.0, 1.0},
  {"scan_timeout", &ControllerParams::scan_timeout,
    "Scan older than this -> safe stop [s]", 0.05, 10.0},
  {"turn_timeout", &ControllerParams::turn_timeout,
    "Turning longer than this -> BLOCKED [s]", 0.5, 120.0},
  {"blocked_retry_period", &ControllerParams::blocked_retry_period,
    "While BLOCKED, retry turning after this many seconds [s]", 0.5, 120.0},
};
}  // namespace

ObstacleAvoidanceNode::ObstacleAvoidanceNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("obstacle_avoidance", options)
{
  // --- parameters -------------------------------------------------------------------------
  const ControllerParams defaults;
  ControllerParams params;
  for (const auto & spec : kSpecs) {
    rcl_interfaces::msg::ParameterDescriptor desc;
    desc.description = spec.description;
    rcl_interfaces::msg::FloatingPointRange range;
    range.from_value = spec.lo;
    range.to_value = spec.hi;
    range.step = 0.0;
    desc.floating_point_range.push_back(range);
    params.*(spec.member) = declare_parameter<double>(spec.name, defaults.*(spec.member), desc);
  }

  rcl_interfaces::msg::ParameterDescriptor rate_desc;
  rate_desc.description = "Control loop rate [Hz] (read-only)";
  rate_desc.read_only = true;
  rcl_interfaces::msg::FloatingPointRange rate_range;
  rate_range.from_value = 1.0;
  rate_range.to_value = 200.0;
  rate_range.step = 0.0;
  rate_desc.floating_point_range.push_back(rate_range);
  const double rate_hz = declare_parameter<double>("control_rate_hz", 20.0, rate_desc);

  const std::string error = validate(params);
  if (!error.empty()) {
    throw std::runtime_error("Invalid controller parameters: " + error);
  }
  avoider_.set_params(params);

  param_cb_handle_ = add_on_set_parameters_callback(
    [this](const std::vector<rclcpp::Parameter> & p) {return on_parameters(p);});

  // --- interfaces -------------------------------------------------------------------------
  scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
    "scan", rclcpp::SensorDataQoS(),
    [this](sensor_msgs::msg::LaserScan::ConstSharedPtr msg) {on_scan(msg);});
  cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
  status_pub_ = create_publisher<ar_interfaces::msg::ControllerStatus>("~/status", 10);

  timer_ = rclcpp::create_timer(
    this, get_clock(), rclcpp::Duration::from_seconds(1.0 / rate_hz), [this]() {on_timer();});

  RCLCPP_INFO(
    get_logger(), "Obstacle avoidance started: %.1f Hz, safe_distance=%.2f m, linear_speed=%.2f m/s",
    rate_hz, params.safe_distance, params.linear_speed);
}

rcl_interfaces::msg::SetParametersResult ObstacleAvoidanceNode::on_parameters(
  const std::vector<rclcpp::Parameter> & parameters)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;

  std::lock_guard<std::mutex> lock(mutex_);
  ControllerParams candidate = avoider_.params();
  for (const auto & parameter : parameters) {
    for (const auto & spec : kSpecs) {
      if (parameter.get_name() != spec.name) {continue;}
      if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE) {
        result.successful = false;
        result.reason = std::string(spec.name) + " must be a double";
        return result;
      }
      candidate.*(spec.member) = parameter.as_double();
    }
  }
  const std::string error = validate(candidate);
  if (!error.empty()) {
    result.successful = false;
    result.reason = error;
    return result;
  }
  avoider_.set_params(candidate);
  return result;
}

void ObstacleAvoidanceNode::on_scan(sensor_msgs::msg::LaserScan::ConstSharedPtr msg)
{
  ScanData data;
  data.angle_min = msg->angle_min;
  data.angle_increment = msg->angle_increment;
  data.range_min = msg->range_min;
  data.range_max = msg->range_max;
  data.ranges = msg->ranges;
  const rclcpp::Time now = get_clock()->now();

  std::lock_guard<std::mutex> lock(mutex_);
  scan_ = std::move(data);
  last_scan_time_ = now;
  has_scan_ = true;
}

void ObstacleAvoidanceNode::on_timer()
{
  const rclcpp::Time now = get_clock()->now();

  Decision decision;
  double scan_age = -1.0;
  bool have_scan = false;
  State previous;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    have_scan = has_scan_;
    scan_age = have_scan ? (now - last_scan_time_).seconds() : std::numeric_limits<double>::infinity();
    decision = avoider_.update(have_scan ? &scan_ : nullptr, scan_age, now.seconds());
    previous = last_state_;
    last_state_ = decision.state;
  }

  geometry_msgs::msg::Twist cmd;
  cmd.linear.x = decision.linear;
  cmd.angular.z = decision.angular;
  cmd_pub_->publish(cmd);

  ar_interfaces::msg::ControllerStatus status;
  status.header.stamp = now;
  status.state = static_cast<uint8_t>(decision.state);
  status.state_name = to_string(decision.state);
  status.front_distance = static_cast<float>(decision.analysis.front_distance);
  status.nearest_distance = static_cast<float>(decision.analysis.nearest_distance);
  status.left_clearance = static_cast<float>(decision.analysis.left_clearance);
  status.right_clearance = static_cast<float>(decision.analysis.right_clearance);
  status.valid_ratio = static_cast<float>(decision.analysis.valid_ratio);
  status.scan_age = have_scan ? static_cast<float>(scan_age) : -1.0F;
  status.linear_cmd = static_cast<float>(decision.linear);
  status.angular_cmd = static_cast<float>(decision.angular);
  status_pub_->publish(status);

  if (first_cycle_ || decision.state != previous) {
    first_cycle_ = false;
    RCLCPP_INFO(
      get_logger(), "state -> %s (front=%.2f m, nearest=%.2f m, valid=%.0f%%)",
      to_string(decision.state), decision.analysis.front_distance,
      decision.analysis.nearest_distance, decision.analysis.valid_ratio * 100.0);
  }
  if (decision.state == State::NO_DATA) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000, "No fresh LaserScan on 'scan' - robot is being held stopped");
  }
}

void ObstacleAvoidanceNode::publish_safe_stop()
{
  cmd_pub_->publish(geometry_msgs::msg::Twist());
}

}  // namespace ar_controller
