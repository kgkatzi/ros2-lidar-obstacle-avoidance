// Unit tests for the pure C++ avoidance logic (no ROS involved).
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <random>

#include "ar_controller/avoidance_logic.hpp"

using ar_controller::ControllerParams;
using ar_controller::Decision;
using ar_controller::ObstacleAvoider;
using ar_controller::ScanData;
using ar_controller::State;

namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr float kInfF = std::numeric_limits<float>::infinity();
constexpr float kNanF = std::numeric_limits<float>::quiet_NaN();

// 360 beams over a full circle, 1 deg apart. Beam i points at angle -pi + i*inc (index 180 = straight ahead).
ScanData make_scan(float fill = kInfF)
{
  ScanData s;
  s.angle_min = -kPi;
  s.angle_increment = 2.0 * kPi / 360.0;
  s.range_min = 0.12;
  s.range_max = 10.0;
  s.ranges.assign(360, fill);
  return s;
}

// Set all beams whose angle (degrees, 0 = ahead, +left) lies in [from_deg, to_deg].
void set_sector(ScanData & s, double from_deg, double to_deg, float value)
{
  for (std::size_t i = 0; i < s.ranges.size(); ++i) {
    const double a = (s.angle_min + static_cast<double>(i) * s.angle_increment) * 180.0 / kPi;
    if (a >= from_deg && a <= to_deg) {s.ranges[i] = value;}
  }
}

ScanData scan_with_front_obstacle(float dist)
{
  ScanData s = make_scan();
  set_sector(s, -10.0, 10.0, dist);
  return s;
}
}  // namespace

// ---------------------------------------------------------------- parameter validation
TEST(Params, DefaultsAreValid)
{
  EXPECT_TRUE(ar_controller::validate(ControllerParams()).empty());
}

TEST(Params, RejectsInconsistentValues)
{
  ControllerParams p;
  p.slow_down_distance = p.safe_distance;  // must be strictly larger
  EXPECT_FALSE(ar_controller::validate(p).empty());

  p = ControllerParams();
  p.emergency_distance = p.safe_distance;  // must be strictly smaller
  EXPECT_FALSE(ar_controller::validate(p).empty());

  p = ControllerParams();
  p.linear_speed = -0.1;
  EXPECT_FALSE(ar_controller::validate(p).empty());

  p = ControllerParams();
  p.angular_speed = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(ar_controller::validate(p).empty());

  p = ControllerParams();
  p.front_half_angle_deg = 95.0;
  EXPECT_FALSE(ar_controller::validate(p).empty());

  p = ControllerParams();
  p.corridor_half_width = 0.0;
  EXPECT_FALSE(ar_controller::validate(p).empty());

  p = ControllerParams();
  p.min_valid_ratio = 1.5;
  EXPECT_FALSE(ar_controller::validate(p).empty());
}

// ---------------------------------------------------------------- scan analysis
TEST(Analysis, FreeSpaceIsUsableAndHasNoFrontObstacle)
{
  const auto a = ar_controller::analyze_scan(make_scan(), ControllerParams());
  EXPECT_TRUE(a.usable);
  EXPECT_DOUBLE_EQ(a.valid_ratio, 1.0);
  EXPECT_TRUE(std::isinf(a.front_distance));
  EXPECT_TRUE(std::isinf(a.nearest_distance));
}

TEST(Analysis, FrontObstacleDistanceIsReported)
{
  const auto a = ar_controller::analyze_scan(scan_with_front_obstacle(0.80F), ControllerParams());
  EXPECT_TRUE(a.usable);
  EXPECT_NEAR(a.front_distance, 0.80, 1e-6);
}

TEST(Analysis, ObstacleBehindTheRobotIsIgnored)
{
  ScanData s = make_scan();
  set_sector(s, 150.0, 180.0, 0.2F);
  set_sector(s, -180.0, -150.0, 0.2F);
  const auto a = ar_controller::analyze_scan(s, ControllerParams());
  EXPECT_TRUE(a.usable);
  EXPECT_TRUE(std::isinf(a.front_distance));
  EXPECT_TRUE(std::isinf(a.nearest_distance));
}

TEST(Analysis, EmptyScanIsUnusable)
{
  ScanData s = make_scan();
  s.ranges.clear();
  EXPECT_FALSE(ar_controller::analyze_scan(s, ControllerParams()).usable);
}

TEST(Analysis, MalformedMetadataIsUnusable)
{
  ScanData s = make_scan();
  s.angle_increment = 0.0;
  EXPECT_FALSE(ar_controller::analyze_scan(s, ControllerParams()).usable);

  s = make_scan();
  s.range_max = s.range_min;  // zero-width range interval
  EXPECT_FALSE(ar_controller::analyze_scan(s, ControllerParams()).usable);

  s = make_scan();
  s.angle_min = kNanF;
  EXPECT_FALSE(ar_controller::analyze_scan(s, ControllerParams()).usable);
}

TEST(Analysis, AllNaNIsUnusable)
{
  const auto a = ar_controller::analyze_scan(make_scan(kNanF), ControllerParams());
  EXPECT_FALSE(a.usable);
  EXPECT_DOUBLE_EQ(a.valid_ratio, 0.0);
}

TEST(Analysis, SparseNaNIsToleratedAndIgnored)
{
  ScanData s = scan_with_front_obstacle(0.9F);
  // Make every 5th beam invalid (20 %); the rest still describes the scene.
  for (std::size_t i = 0; i < s.ranges.size(); i += 5) {s.ranges[i] = kNanF;}
  const auto a = ar_controller::analyze_scan(s, ControllerParams());
  EXPECT_TRUE(a.usable);
  EXPECT_NEAR(a.front_distance, 0.9, 1e-6);
}

TEST(Analysis, MostlyNaNFrontSectorIsUnusable)
{
  ScanData s = make_scan();
  set_sector(s, -30.0, 30.0, kNanF);
  set_sector(s, -3.0, 3.0, 5.0F);  // a few valid beams (about 10 %) are below min_valid_ratio
  EXPECT_FALSE(ar_controller::analyze_scan(s, ControllerParams()).usable);
}

TEST(Analysis, NegativeInfinityMeansObstacleTooCloseToMeasure)
{
  ScanData s = make_scan();
  set_sector(s, -2.0, 2.0, -kInfF);
  const auto a = ar_controller::analyze_scan(s, ControllerParams());
  EXPECT_TRUE(a.usable);
  EXPECT_DOUBLE_EQ(a.front_distance, 0.0);
}

TEST(Analysis, FiniteReadingsOutsideSensorLimitsAreInvalidNotObstacles)
{
  ScanData s = make_scan();
  s.range_min = 0.0;                       // so that only min_detection_distance applies
  set_sector(s, -2.0, 2.0, 0.05F);         // < min_detection_distance (0.10): noise
  set_sector(s, 10.0, 12.0, 42.0F);        // > range_max: invalid
  const auto a = ar_controller::analyze_scan(s, ControllerParams());
  EXPECT_TRUE(a.usable);
  EXPECT_TRUE(std::isinf(a.front_distance));
  EXPECT_LT(a.valid_ratio, 1.0);
}


TEST(Analysis, ObstacleOutsideTheCorridorDoesNotCountAsInTheWay)
{
  ControllerParams p;  // corridor_half_width = 0.35, front sector +-35 deg
  ScanData s = make_scan();
  // A wall 0.45 m to the left, seen by beams between 20 and 35 deg: lateral offset 0.45 > 0.35.
  for (std::size_t i = 0; i < s.ranges.size(); ++i) {
    const double a = (s.angle_min + static_cast<double>(i) * s.angle_increment);
    if (a > 0.3 && a < 0.62) {s.ranges[i] = static_cast<float>(0.45 / std::sin(a));}
  }
  const auto a = ar_controller::analyze_scan(s, p);
  EXPECT_TRUE(a.usable);
  EXPECT_TRUE(std::isinf(a.front_distance));
  EXPECT_LT(a.nearest_distance, 1.0);  // still seen by the emergency check
}

TEST(Analysis, ObstacleInsideTheCorridorCounts)
{
  ScanData s = make_scan();
  for (std::size_t i = 0; i < s.ranges.size(); ++i) {
    const double a = (s.angle_min + static_cast<double>(i) * s.angle_increment);
    if (a > 0.3 && a < 0.62) {s.ranges[i] = static_cast<float>(0.30 / std::sin(a));}  // lateral 0.30
  }
  const auto a = ar_controller::analyze_scan(s, ControllerParams());
  EXPECT_LT(a.front_distance, 1.1);
}

// ---------------------------------------------------------------- avoider behaviour
TEST(Avoider, ClearPathCruisesAtFullSpeed)
{
  ObstacleAvoider avoider;
  const ScanData s = make_scan();
  const Decision d = avoider.update(&s, 0.0, 0.0);
  EXPECT_EQ(d.state, State::CRUISING);
  EXPECT_DOUBLE_EQ(d.linear, avoider.params().linear_speed);
  EXPECT_DOUBLE_EQ(d.angular, 0.0);
}

TEST(Avoider, SlowsDownWhenObstacleApproaches)
{
  ObstacleAvoider avoider;
  const ScanData far_scan = scan_with_front_obstacle(1.25F);
  const ScanData near_scan = scan_with_front_obstacle(0.70F);
  const double v_far = avoider.update(&far_scan, 0.0, 0.0).linear;
  const double v_near = avoider.update(&near_scan, 0.0, 0.1).linear;
  EXPECT_LT(v_far, avoider.params().linear_speed);
  EXPECT_LT(v_near, v_far);
  EXPECT_GT(v_near, 0.0);
}

TEST(Avoider, NeverCreepsBelowMinimumSpeedBeforeTheSafeDistance)
{
  ObstacleAvoider avoider;
  const ScanData s = scan_with_front_obstacle(0.62F);  // just outside safe_distance
  const Decision d = avoider.update(&s, 0.0, 0.0);
  EXPECT_EQ(d.state, State::CRUISING);
  EXPECT_GE(d.linear, avoider.params().min_speed_ratio * avoider.params().linear_speed - 1e-9);
}

TEST(Avoider, StopsAndTurnsWhenObstacleWithinSafeDistance)
{
  ObstacleAvoider avoider;
  const ScanData s = scan_with_front_obstacle(0.55F);
  const Decision d = avoider.update(&s, 0.0, 0.0);
  EXPECT_EQ(d.state, State::TURNING);
  EXPECT_DOUBLE_EQ(d.linear, 0.0);
  EXPECT_DOUBLE_EQ(std::fabs(d.angular), avoider.params().angular_speed);
}

TEST(Avoider, NoForwardMotionForAnyFrontDistanceInsideSafeDistance)
{
  // Valid readings between the sensor's range_min (0.12) and safe_distance (0.60).
  for (double front = 0.15; front <= 0.58; front += 0.05) {
    ObstacleAvoider avoider;
    const ScanData s = scan_with_front_obstacle(static_cast<float>(front));
    const Decision d = avoider.update(&s, 0.0, 0.0);
    EXPECT_DOUBLE_EQ(d.linear, 0.0) << "front=" << front;
  }
  // Obstacle closer than the sensor can measure (-inf per REP-117) must also stop the robot.
  ObstacleAvoider avoider;
  const ScanData s = scan_with_front_obstacle(-kInfF);
  EXPECT_DOUBLE_EQ(avoider.update(&s, 0.0, 0.0).linear, 0.0);
}

TEST(Avoider, TurnsTowardsTheFreerSide)
{
  {
    ObstacleAvoider avoider;  // right side partly blocked, left wide open -> turn left (+)
    ScanData s = scan_with_front_obstacle(0.5F);
    set_sector(s, -100.0, -40.0, 0.8F);
    EXPECT_GT(avoider.update(&s, 0.0, 0.0).angular, 0.0);
  }
  {
    ObstacleAvoider avoider;  // mirrored -> turn right (-)
    ScanData s = scan_with_front_obstacle(0.5F);
    set_sector(s, 40.0, 100.0, 0.8F);
    EXPECT_LT(avoider.update(&s, 0.0, 0.0).angular, 0.0);
  }
}

TEST(Avoider, EmergencyObstacleBesideTheRobotMakesItTurnAway)
{
  ObstacleAvoider avoider;
  ScanData s = make_scan();
  set_sector(s, 68.0, 72.0, 0.25F);  // outside the front sector, on the left, very close
  const Decision d = avoider.update(&s, 0.0, 0.0);
  EXPECT_EQ(d.state, State::TURNING);
  EXPECT_DOUBLE_EQ(d.linear, 0.0);
  EXPECT_LT(d.angular, 0.0);  // obstacle on the left -> rotate right
}

TEST(Avoider, HysteresisKeepsTurningUntilClearMarginIsReached)
{
  ObstacleAvoider avoider;
  const ScanData blocked = scan_with_front_obstacle(0.5F);
  EXPECT_EQ(avoider.update(&blocked, 0.0, 0.0).state, State::TURNING);

  // 0.7 m is beyond safe_distance (0.6) but inside safe_distance + clear_margin (0.8): keep turning.
  const ScanData marginal = scan_with_front_obstacle(0.7F);
  const Decision d1 = avoider.update(&marginal, 0.0, 0.1);
  EXPECT_EQ(d1.state, State::TURNING);
  EXPECT_DOUBLE_EQ(d1.linear, 0.0);

  const ScanData clear = scan_with_front_obstacle(0.95F);
  const Decision d2 = avoider.update(&clear, 0.0, 0.2);
  EXPECT_EQ(d2.state, State::CRUISING);
  EXPECT_GT(d2.linear, 0.0);
}

TEST(Avoider, TurnDirectionIsKeptWhileTurning)
{
  ObstacleAvoider avoider;
  ScanData s = scan_with_front_obstacle(0.5F);
  set_sector(s, 40.0, 100.0, 0.7F);  // right is open -> turn right
  const double first = avoider.update(&s, 0.0, 0.0).angular;
  ASSERT_LT(first, 0.0);

  // Scene changes so that left now looks freer: direction must not flip mid-turn.
  ScanData s2 = scan_with_front_obstacle(0.5F);
  set_sector(s2, -100.0, -40.0, 0.7F);
  EXPECT_DOUBLE_EQ(avoider.update(&s2, 0.0, 0.1).angular, first);
}

// ---------------------------------------------------------------- sensor failure handling
TEST(Avoider, NoScanMeansSafeStop)
{
  ObstacleAvoider avoider;
  const Decision d = avoider.update(nullptr, std::numeric_limits<double>::infinity(), 0.0);
  EXPECT_EQ(d.state, State::NO_DATA);
  EXPECT_DOUBLE_EQ(d.linear, 0.0);
  EXPECT_DOUBLE_EQ(d.angular, 0.0);
}

TEST(Avoider, StaleScanMeansSafeStop)
{
  ObstacleAvoider avoider;
  const ScanData s = make_scan();
  EXPECT_EQ(avoider.update(&s, 0.1, 0.0).state, State::CRUISING);
  const Decision d = avoider.update(&s, avoider.params().scan_timeout + 0.01, 0.1);
  EXPECT_EQ(d.state, State::NO_DATA);
  EXPECT_DOUBLE_EQ(d.linear, 0.0);
  EXPECT_DOUBLE_EQ(d.angular, 0.0);
}

TEST(Avoider, NaNOrNegativeScanAgeIsTreatedAsStale)
{
  ObstacleAvoider avoider;
  const ScanData s = make_scan();
  EXPECT_EQ(avoider.update(&s, std::numeric_limits<double>::quiet_NaN(), 0.0).state, State::NO_DATA);
  EXPECT_EQ(avoider.update(&s, -1.0, 0.1).state, State::NO_DATA);  // e.g. simulation time jumped back
}

TEST(Avoider, InvalidScanStopsAndRecovers)
{
  ObstacleAvoider avoider;
  const ScanData ok = make_scan();
  const ScanData bad = make_scan(kNanF);
  EXPECT_EQ(avoider.update(&ok, 0.0, 0.0).state, State::CRUISING);

  const Decision d = avoider.update(&bad, 0.0, 0.1);
  EXPECT_EQ(d.state, State::INVALID_DATA);
  EXPECT_DOUBLE_EQ(d.linear, 0.0);
  EXPECT_DOUBLE_EQ(d.angular, 0.0);

  EXPECT_EQ(avoider.update(&ok, 0.0, 0.2).state, State::CRUISING);  // recovers automatically
}

TEST(Avoider, NoDataWhileTurningResetsToSafeStateAndReevaluates)
{
  ObstacleAvoider avoider;
  const ScanData blocked = scan_with_front_obstacle(0.4F);
  EXPECT_EQ(avoider.update(&blocked, 0.0, 0.0).state, State::TURNING);
  EXPECT_EQ(avoider.update(nullptr, 99.0, 0.1).state, State::NO_DATA);
  // With data again and the obstacle still there, it turns again (not drives forward).
  const Decision d = avoider.update(&blocked, 0.0, 0.2);
  EXPECT_EQ(d.state, State::TURNING);
  EXPECT_DOUBLE_EQ(d.linear, 0.0);
}

// ---------------------------------------------------------------- blocked behaviour
TEST(Avoider, EnclosedRobotBecomesBlockedThenRetriesOppositeDirection)
{
  ObstacleAvoider avoider;
  const ScanData enclosed = make_scan(0.45F);  // obstacles all around
  double t = 0.0;
  Decision d = avoider.update(&enclosed, 0.0, t);
  ASSERT_EQ(d.state, State::TURNING);
  const double first_dir = d.angular;

  const double dt = 0.05;
  const ControllerParams p = avoider.params();
  while (t <= p.turn_timeout + 0.2) {
    t += dt;
    d = avoider.update(&enclosed, 0.0, t);
  }
  EXPECT_EQ(d.state, State::BLOCKED);
  EXPECT_DOUBLE_EQ(d.linear, 0.0);
  EXPECT_DOUBLE_EQ(d.angular, 0.0);

  while (t <= p.turn_timeout + p.blocked_retry_period + 0.4) {
    t += dt;
    d = avoider.update(&enclosed, 0.0, t);
  }
  EXPECT_EQ(d.state, State::TURNING);
  EXPECT_DOUBLE_EQ(d.angular, -first_dir);
}

TEST(Avoider, BlockedRecoversWhenPathClears)
{
  ObstacleAvoider avoider;
  const ScanData enclosed = make_scan(0.45F);
  double t = 0.0;
  avoider.update(&enclosed, 0.0, t);
  while (t <= avoider.params().turn_timeout + 0.2) {
    t += 0.05;
    avoider.update(&enclosed, 0.0, t);
  }
  ASSERT_EQ(avoider.state(), State::BLOCKED);
  const ScanData clear = make_scan();
  EXPECT_EQ(avoider.update(&clear, 0.0, t + 0.05).state, State::CRUISING);
}

// ---------------------------------------------------------------- command limits (property test)
TEST(Avoider, CommandsAlwaysStayWithinLimitsForArbitraryScans)
{
  ControllerParams p;
  p.linear_speed = 0.25;
  p.angular_speed = 0.6;
  ASSERT_TRUE(ar_controller::validate(p).empty());
  ObstacleAvoider avoider(p);

  std::mt19937 rng(12345);
  std::uniform_real_distribution<float> any_range(-1.0F, 15.0F);
  std::uniform_int_distribution<int> kind(0, 9);
  const float specials[] = {kNanF, kInfF, -kInfF, 0.0F, 0.12F, 10.0F, 1e30F, -5.0F};
  std::uniform_int_distribution<std::size_t> pick(0, sizeof(specials) / sizeof(specials[0]) - 1);

  double t = 0.0;
  for (int iter = 0; iter < 20000; ++iter) {
    ScanData s = make_scan();
    for (auto & r : s.ranges) {
      r = kind(rng) < 2 ? specials[pick(rng)] : any_range(rng);
    }
    const double age = (iter % 7 == 0) ? 1.0 : 0.05;  // sometimes stale
    t += 0.05;
    const Decision d = avoider.update((iter % 11 == 0) ? nullptr : &s, age, t);

    ASSERT_TRUE(std::isfinite(d.linear));
    ASSERT_TRUE(std::isfinite(d.angular));
    ASSERT_GE(d.linear, 0.0);
    ASSERT_LE(d.linear, p.linear_speed);
    ASSERT_LE(std::fabs(d.angular), p.angular_speed);
    if (d.state != State::CRUISING) {
      ASSERT_DOUBLE_EQ(d.linear, 0.0) << "state=" << ar_controller::to_string(d.state);
    }
    if (d.state == State::NO_DATA || d.state == State::INVALID_DATA || d.state == State::BLOCKED) {
      ASSERT_DOUBLE_EQ(d.angular, 0.0);
    }
  }
}
