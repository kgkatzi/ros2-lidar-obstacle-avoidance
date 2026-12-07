#include "ar_controller/avoidance_logic.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>

namespace ar_controller
{

namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr double kTieEpsilon = 0.05;  // clearance difference [m] below which both sides count as equal

double normalize_angle(double a)
{
  return std::atan2(std::sin(a), std::cos(a));
}

double deg2rad(double d)
{
  return d * kPi / 180.0;
}
}  // namespace

std::string validate(const ControllerParams & p)
{
  std::ostringstream err;
  auto finite_pos = [](double v) {return std::isfinite(v) && v > 0.0;};
  if (!finite_pos(p.linear_speed)) {err << "linear_speed must be > 0; ";}
  if (!finite_pos(p.angular_speed)) {err << "angular_speed must be > 0; ";}
  if (!finite_pos(p.safe_distance)) {err << "safe_distance must be > 0; ";}
  if (!std::isfinite(p.slow_down_distance) || p.slow_down_distance <= p.safe_distance) {
    err << "slow_down_distance must be > safe_distance; ";
  }
  if (!std::isfinite(p.emergency_distance) || p.emergency_distance <= 0.0 ||
    p.emergency_distance >= p.safe_distance)
  {
    err << "emergency_distance must be in (0, safe_distance); ";
  }
  if (!std::isfinite(p.min_speed_ratio) || p.min_speed_ratio <= 0.0 || p.min_speed_ratio > 1.0) {
    err << "min_speed_ratio must be in (0, 1]; ";
  }
  if (!std::isfinite(p.min_detection_distance) || p.min_detection_distance < 0.0 ||
    p.min_detection_distance >= p.emergency_distance)
  {
    err << "min_detection_distance must be in [0, emergency_distance); ";
  }
  if (!std::isfinite(p.front_half_angle_deg) || p.front_half_angle_deg <= 0.0 ||
    p.front_half_angle_deg >= 90.0)
  {
    err << "front_half_angle_deg must be in (0, 90); ";
  }
  if (!finite_pos(p.corridor_half_width)) {err << "corridor_half_width must be > 0; ";}
  if (!std::isfinite(p.side_sector_max_deg) || p.side_sector_max_deg <= p.front_half_angle_deg ||
    p.side_sector_max_deg > 180.0)
  {
    err << "side_sector_max_deg must be in (front_half_angle_deg, 180]; ";
  }
  if (!std::isfinite(p.clearance_cap) || p.clearance_cap <= p.safe_distance) {
    err << "clearance_cap must be > safe_distance; ";
  }
  if (!std::isfinite(p.clear_margin) || p.clear_margin < 0.0) {
    err << "clear_margin must be >= 0; ";
  }
  if (!std::isfinite(p.min_valid_ratio) || p.min_valid_ratio < 0.0 || p.min_valid_ratio > 1.0) {
    err << "min_valid_ratio must be in [0, 1]; ";
  }
  if (!finite_pos(p.scan_timeout)) {err << "scan_timeout must be > 0; ";}
  if (!finite_pos(p.turn_timeout)) {err << "turn_timeout must be > 0; ";}
  if (!finite_pos(p.blocked_retry_period)) {err << "blocked_retry_period must be > 0; ";}
  return err.str();
}

const char * to_string(State s)
{
  switch (s) {
    case State::CRUISING: return "CRUISING";
    case State::TURNING: return "TURNING";
    case State::BLOCKED: return "BLOCKED";
    case State::NO_DATA: return "NO_DATA";
    case State::INVALID_DATA: return "INVALID_DATA";
  }
  return "UNKNOWN";
}

ScanAnalysis analyze_scan(const ScanData & scan, const ControllerParams & p)
{
  ScanAnalysis out;

  // Malformed scan metadata -> unusable (never guess).
  if (scan.ranges.empty() || !std::isfinite(scan.angle_min) ||
    !std::isfinite(scan.angle_increment) || scan.angle_increment == 0.0 ||
    !std::isfinite(scan.range_min) || !std::isfinite(scan.range_max) ||
    scan.range_min < 0.0 || scan.range_max <= scan.range_min)
  {
    return out;
  }

  const double front_half = deg2rad(p.front_half_angle_deg);
  const double side_max = deg2rad(p.side_sector_max_deg);
  const double lower = std::max(scan.range_min, p.min_detection_distance);

  std::size_t front_total = 0;
  std::size_t front_valid = 0;
  double left_sum = 0.0;
  double right_sum = 0.0;
  std::size_t left_n = 0;
  std::size_t right_n = 0;

  for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
    const double angle =
      normalize_angle(scan.angle_min + static_cast<double>(i) * scan.angle_increment);
    const double abs_angle = std::fabs(angle);
    if (abs_angle > std::max(side_max, kPi / 2.0)) {
      continue;  // behind the robot: irrelevant for forward motion
    }

    const double r = static_cast<double>(scan.ranges[i]);

    // Classify the reading (REP-117 conventions).
    bool valid = false;
    double dist = kInf;       // obstacle distance (inf = no obstacle)
    double clearance = 0.0;   // value used for side clearance averaging
    if (std::isnan(r)) {
      valid = false;
    } else if (std::isinf(r)) {
      valid = true;
      if (r > 0.0) {          // +inf: nothing within range_max
        dist = kInf;
        clearance = p.clearance_cap;
      } else {                // -inf: something closer than the sensor can measure
        dist = 0.0;
        clearance = 0.0;
      }
    } else if (r >= lower && r <= scan.range_max) {
      valid = true;
      dist = r;
      clearance = std::min(r, p.clearance_cap);
    }

    const bool in_front = abs_angle <= front_half;
    if (in_front) {
      ++front_total;
      if (valid) {++front_valid;}
    }
    if (!valid) {continue;}

    if (in_front) {
      // Only obstacles inside the swept corridor (lateral offset small enough) are "in the way".
      // Walls running alongside the robot at the edge of the sector must not slow it down.
      const bool in_corridor =
        !std::isfinite(dist) ? false : (dist * std::sin(abs_angle) <= p.corridor_half_width);
      if (in_corridor) {
        out.front_distance = std::min(out.front_distance, dist);
      }
    }
    if (abs_angle <= kPi / 4.0 && dist < out.nearest_distance) {
      out.nearest_distance = dist;
      out.nearest_angle = angle;
    }
    if (!in_front && abs_angle <= side_max) {
      if (angle > 0.0) {
        left_sum += clearance;
        ++left_n;
      } else {
        right_sum += clearance;
        ++right_n;
      }
    }
  }

  out.valid_ratio = front_total > 0 ?
    static_cast<double>(front_valid) / static_cast<double>(front_total) : 0.0;
  out.left_clearance = left_n > 0 ? left_sum / static_cast<double>(left_n) : 0.0;
  out.right_clearance = right_n > 0 ? right_sum / static_cast<double>(right_n) : 0.0;
  out.usable = front_total > 0 && front_valid > 0 && out.valid_ratio >= p.min_valid_ratio;
  return out;
}

ObstacleAvoider::ObstacleAvoider(const ControllerParams & params)
: params_(params) {}

void ObstacleAvoider::set_params(const ControllerParams & params) {params_ = params;}

void ObstacleAvoider::reset()
{
  state_ = State::NO_DATA;
  turn_direction_ = 0;
}

bool ObstacleAvoider::is_clear(const ScanAnalysis & a) const
{
  return a.front_distance > params_.safe_distance + params_.clear_margin ;//&&
        // a.nearest_distance >= params_.emergency_distance + params_.clear_margin;
}

Decision ObstacleAvoider::clamp(Decision d) const
{
  // Last line of defence: whatever the logic computed, commands stay inside the configured limits
  // and are never NaN/inf. Reverse motion is never commanded.
  if (!std::isfinite(d.linear)) {d.linear = 0.0;}
  if (!std::isfinite(d.angular)) {d.angular = 0.0;}
  d.linear = std::min(std::max(d.linear, 0.0), params_.linear_speed);
  d.angular = std::min(std::max(d.angular, -params_.angular_speed), params_.angular_speed);
  return d;
}

Decision ObstacleAvoider::stop(State s, const ScanAnalysis & a) const
{
  Decision d;
  d.state = s;
  d.linear = 0.0;
  d.angular = 0.0;
  d.analysis = a;
  return d;
}

Decision ObstacleAvoider::cruise(const ScanAnalysis & a) const
{
  Decision d;
  d.state = State::CRUISING;
  d.analysis = a;
  double ratio = 1.0;
  if (std::isfinite(a.front_distance)) {
    ratio = (a.front_distance - params_.safe_distance) /
      (params_.slow_down_distance - params_.safe_distance);
    ratio = std::min(std::max(ratio, 0.0), 1.0);
  }
  d.linear = params_.linear_speed *
    (params_.min_speed_ratio + (1.0 - params_.min_speed_ratio) * ratio);
  d.angular = 0.0;
  return clamp(d);
}

void ObstacleAvoider::begin_turn(const ScanAnalysis & a, double now, int forced_direction)
{
  int dir = forced_direction;
  if (dir == 0) {
    if (a.nearest_distance < params_.emergency_distance) {
      // Something is very close: rotate away from it (obstacle on the left -> turn right).
      dir = a.nearest_angle > 0.0 ? -1 : 1;
    } else if (std::fabs(a.left_clearance - a.right_clearance) < kTieEpsilon) {
      dir = last_turn_direction_;
    } else {
      dir = a.left_clearance > a.right_clearance ? 1 : -1;
    }
  }
  turn_direction_ = dir;
  last_turn_direction_ = dir;
  turn_started_ = now;
  state_ = State::TURNING;
}

Decision ObstacleAvoider::turn_command(const ScanAnalysis & a) const
{
  Decision d;
  d.state = State::TURNING;
  d.analysis = a;
  d.linear = 0.0;
  d.angular = static_cast<double>(turn_direction_) * params_.angular_speed;
  return clamp(d);
}

Decision ObstacleAvoider::update(const ScanData * scan, double scan_age, double now)
{
  // 1. No data / stale data -> safe stop. A NaN age is treated as stale (the negated >= matters).
  if (scan == nullptr || !(scan_age >= 0.0) || scan_age > params_.scan_timeout) {
    state_ = State::NO_DATA;
    turn_direction_ = 0;
    return stop(State::NO_DATA, ScanAnalysis());
  }

  // 2. Untrustworthy scan -> safe stop.
  const ScanAnalysis a = analyze_scan(*scan, params_);
  if (!a.usable) {
    state_ = State::INVALID_DATA;
    turn_direction_ = 0;
    return stop(State::INVALID_DATA, a);
  }

  const bool blocked_ahead =
    a.front_distance <= params_.safe_distance || a.nearest_distance < params_.emergency_distance;

  switch (state_) {
    case State::NO_DATA:
    case State::INVALID_DATA:
    case State::CRUISING:
      if (blocked_ahead) {
        begin_turn(a, now, 0);
        return turn_command(a);
      }
      state_ = State::CRUISING;
      return cruise(a);

    case State::TURNING:
      if (is_clear(a)) {
        state_ = State::CRUISING;
        return cruise(a);
      }
      if (now - turn_started_ > params_.turn_timeout) {
        state_ = State::BLOCKED;
        blocked_since_ = now;
        turn_direction_ = 0;
        return stop(State::BLOCKED, a);
      }
      return turn_command(a);

    case State::BLOCKED:
      if (is_clear(a)) {
        state_ = State::CRUISING;
        return cruise(a);
      }
      if (now - blocked_since_ > params_.blocked_retry_period) {
        begin_turn(a, now, -last_turn_direction_);
        return turn_command(a);
      }
      return stop(State::BLOCKED, a);
  }
  return stop(State::NO_DATA, a);  // unreachable, keeps compilers quiet
}

}  // namespace ar_controller
