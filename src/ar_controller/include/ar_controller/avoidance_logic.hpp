// Pure C++ obstacle avoidance logic. No ROS, no Gazebo: only plain data in, plain data out.
// This is deliberately separated from the ROS node so that it can be unit tested
// and reused with any range sensor / simulator.
#ifndef AR_CONTROLLER__AVOIDANCE_LOGIC_HPP_
#define AR_CONTROLLER__AVOIDANCE_LOGIC_HPP_

#include <cstdint>
#include <limits>
#include <string>
#include <vector>

namespace ar_controller
{

/// Tunable controller parameters (distances in m, speeds in m/s and rad/s, angles in deg).
struct ControllerParams
{
  double linear_speed{0.30};            ///< Maximum forward speed while cruising.
  double angular_speed{0.80};           ///< Yaw rate used when turning in place.
  double safe_distance{0.60};           ///< Obstacle in front sector closer than this -> stop and turn.
  double slow_down_distance{1.30};      ///< Start decelerating when an obstacle is closer than this.
  double emergency_distance{0.32};      ///< Obstacle anywhere in the forward half-plane closer than this -> no forward motion.
  double min_speed_ratio{0.25};         ///< Fraction of linear_speed kept while decelerating (avoids creeping forever).
  double min_detection_distance{0.10};  ///< Finite readings below this are treated as noise / self-hits and ignored.
  double front_half_angle_deg{35.0};    ///< Half opening angle of the front sector.
  double corridor_half_width{0.35};     ///< Only obstacles whose lateral offset is within this count as "in the way".
  double side_sector_max_deg{100.0};    ///< Outer edge of the left/right clearance sectors.
  double clearance_cap{3.0};            ///< Distances are capped to this value when computing side clearance.
  double clear_margin{0.20};            ///< Hysteresis: extra free distance needed to stop turning.
  double min_valid_ratio{0.30};         ///< Minimum fraction of valid beams in the front sector.
  double scan_timeout{0.50};            ///< Scan older than this [s] -> safe stop.
  double turn_timeout{5.0};            ///< Turning longer than this [s] -> BLOCKED.
  double blocked_retry_period{5.0};     ///< While BLOCKED, retry turning after this many seconds.
};

/// Returns an empty string if the parameters are consistent, otherwise a human readable reason.
std::string validate(const ControllerParams & p);

/// Minimal LaserScan-like container (REP-103: x forward, y left, angles counter-clockwise).
struct ScanData
{
  double angle_min{0.0};
  double angle_increment{0.0};
  double range_min{0.0};
  double range_max{0.0};
  std::vector<float> ranges;
};

/// Controller states. Numeric values match ar_interfaces/msg/ControllerStatus constants.
enum class State : std::uint8_t
{
  CRUISING = 0,
  TURNING = 1,
  BLOCKED = 2,
  NO_DATA = 3,
  INVALID_DATA = 4
};

const char * to_string(State s);

/// Result of analysing a single scan.
struct ScanAnalysis
{
  bool usable{false};        ///< False if the scan cannot be trusted (malformed or too few valid beams).
  double valid_ratio{0.0};   ///< Valid beams / total beams in the front sector.
  double front_distance{std::numeric_limits<double>::infinity()};    ///< Nearest obstacle in front sector.
  double nearest_distance{std::numeric_limits<double>::infinity()};  ///< Nearest obstacle in forward half-plane.
  double nearest_angle{0.0}; ///< Angle [rad] of the nearest obstacle (positive = left).
  double left_clearance{0.0};
  double right_clearance{0.0};
};

/// Analyse one scan. Handles NaN (invalid), +inf (nothing in range), -inf (closer than min range),
/// finite readings outside [range_min, range_max] (invalid) and empty / malformed scans.
ScanAnalysis analyze_scan(const ScanData & scan, const ControllerParams & p);

/// Output of one control cycle.
struct Decision
{
  State state{State::NO_DATA};
  double linear{0.0};   ///< [m/s]
  double angular{0.0};  ///< [rad/s], positive = counter-clockwise (left)
  ScanAnalysis analysis;
};

/// Stateful avoidance policy:
///   CRUISING -> TURNING -> CRUISING          (obstacle ahead, free direction exists)
///   TURNING  -> BLOCKED -> TURNING ...       (no free direction found within turn_timeout)
///   any      -> NO_DATA / INVALID_DATA       (sensor problem; velocity forced to zero)
class ObstacleAvoider
{
public:
  explicit ObstacleAvoider(const ControllerParams & params = ControllerParams());

  /// Replace parameters (caller must have validated them). Does not reset the state machine.
  void set_params(const ControllerParams & params);
  const ControllerParams & params() const {return params_;}
  State state() const {return state_;}
  void reset();

  /// Compute one command.
  /// @param scan      latest scan or nullptr if none was received yet
  /// @param scan_age  seconds since the scan was received (NaN/negative are treated as stale)
  /// @param now       monotonic time in seconds (only differences are used)
  Decision update(const ScanData * scan, double scan_age, double now);

private:
  bool is_clear(const ScanAnalysis & a) const;
  Decision cruise(const ScanAnalysis & a) const;
  Decision stop(State s, const ScanAnalysis & a) const;
  void begin_turn(const ScanAnalysis & a, double now, int forced_direction);
  Decision turn_command(const ScanAnalysis & a) const;
  Decision clamp(Decision d) const;

  ControllerParams params_;
  State state_{State::NO_DATA};
  int turn_direction_{0};       ///< +1 = left (CCW), -1 = right (CW)
  int last_turn_direction_{1};
  double turn_started_{0.0};
  double blocked_since_{0.0};
};

}  // namespace ar_controller

#endif  // AR_CONTROLLER__AVOIDANCE_LOGIC_HPP_
