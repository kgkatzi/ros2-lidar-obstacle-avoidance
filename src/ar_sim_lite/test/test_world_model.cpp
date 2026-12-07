#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <random>

#include "ar_sim_lite/world_model.hpp"

using ar_sim_lite::Box;
using ar_sim_lite::Circle;
using ar_sim_lite::Pose2D;
using ar_sim_lite::ScanConfig;
using ar_sim_lite::World;

namespace
{
constexpr double kPi = 3.14159265358979323846;

World make_world()
{
  // 10 x 10 arena, one box and one cylinder.
  return World(
    Box{-5.0, -5.0, 5.0, 5.0},
    {Circle{3.0, 0.0, 0.5}},
    {Box{-2.0, -1.0, -1.0, 1.0}});
}
}  // namespace

TEST(Raycast, HitsArenaWalls)
{
  const World w = make_world();
  EXPECT_NEAR(w.raycast(0.0, 3.0, kPi / 2.0), 2.0, 1e-9);   // north wall at y = 5
  EXPECT_NEAR(w.raycast(0.0, 3.0, -kPi / 2.0), 8.0, 1e-9);  // south wall at y = -5
  EXPECT_NEAR(w.raycast(0.0, 3.0, kPi), 5.0, 1e-9);         // west wall at x = -5
}

TEST(Raycast, HitsCircleAtExpectedDistance)
{
  const World w = make_world();
  EXPECT_NEAR(w.raycast(0.0, 0.0, 0.0), 2.5, 1e-9);  // surface of the cylinder at x = 2.5
}

TEST(Raycast, HitsBoxFaceAtExpectedDistance)
{
  const World w = make_world();
  EXPECT_NEAR(w.raycast(0.0, 0.0, kPi), 1.0, 1e-9);  // east face of the box at x = -1
}

TEST(Raycast, MissesCircleWhenRayPassesBesideIt)
{
  const World w = make_world();
  // Ray along y = 0.6 passes above the circle (centre y = 0, radius 0.5) and hits the east wall.
  EXPECT_NEAR(w.raycast(0.0, 0.6, 0.0), 5.0, 1e-9);
}

TEST(Raycast, DiagonalRayToCorner)
{
  const World w = make_world();
  EXPECT_NEAR(w.raycast(0.0, 4.0, kPi / 4.0), std::sqrt(2.0), 1e-9);  // hits y = 5 wall after 1 m of y
}

TEST(Raycast, OriginInsideObstacleReturnsZero)
{
  const World w = make_world();
  EXPECT_DOUBLE_EQ(w.raycast(3.0, 0.0, 0.0), 0.0);
  EXPECT_DOUBLE_EQ(w.raycast(-1.5, 0.0, 0.0), 0.0);
}

TEST(Clearance, DistanceToNearestSurface)
{
  const World w = make_world();
  EXPECT_NEAR(w.clearance(0.0, 0.0), 1.0, 1e-9);   // box face at x = -1
  EXPECT_NEAR(w.clearance(3.0, 2.0), 1.5, 1e-9);   // circle surface
  EXPECT_NEAR(w.clearance(4.5, -4.5), 0.5, 1e-9);  // walls
  EXPECT_DOUBLE_EQ(w.clearance(3.0, 0.0), 0.0);    // inside the cylinder
}

TEST(Scan, FollowsGazeboConventions)
{
  const World w = make_world();
  ScanConfig cfg;
  cfg.samples = 360;
  std::mt19937 rng(1);

  // Sensor right next to the box, facing it: hits closer than range_min -> -inf.
  Pose2D close{-0.9, 0.0, kPi};
  auto r = ar_sim_lite::simulate_scan(w, close, cfg, rng);
  bool saw_neg_inf = false;
  for (float v : r) {saw_neg_inf = saw_neg_inf || (std::isinf(v) && v < 0.0F);}
  EXPECT_TRUE(saw_neg_inf);

  // Short range_max: nothing in range -> +inf.
  cfg.range_max = 1.0;
  r = ar_sim_lite::simulate_scan(w, Pose2D{0.0, 3.0, 0.0}, cfg, rng);
  for (float v : r) {EXPECT_TRUE(std::isinf(v) && v > 0.0F);}
}

TEST(Scan, DropoutProducesNaN)
{
  const World w = make_world();
  ScanConfig cfg;
  cfg.dropout_probability = 0.5;
  std::mt19937 rng(7);
  const auto r = ar_sim_lite::simulate_scan(w, Pose2D{0.0, 3.0, 0.0}, cfg, rng);
  std::size_t nan_count = 0;
  for (float v : r) {nan_count += std::isnan(v) ? 1U : 0U;}
  EXPECT_GT(nan_count, 100U);
  EXPECT_LT(nan_count, 260U);
}

TEST(Scan, AngleConventionIsCounterClockwiseFromForward)
{
  const World w = make_world();
  ScanConfig cfg;
  cfg.angle_min = -kPi / 2.0;
  cfg.angle_max = kPi / 2.0;
  cfg.samples = 3;  // right, ahead, left
  std::mt19937 rng(1);
  const auto r = ar_sim_lite::simulate_scan(w, Pose2D{0.0, 0.0, kPi / 2.0}, cfg, rng);  // facing +y
  ASSERT_EQ(r.size(), 3U);
  EXPECT_NEAR(r[0], 2.5, 1e-5);  // right of +y is +x: cylinder surface at x = 2.5
  EXPECT_NEAR(r[1], 5.0, 1e-5);  // straight ahead (+y): arena wall at y = 5
  EXPECT_NEAR(r[2], 1.0, 1e-5);  // left of +y is -x: east face of the box at x = -1
}

TEST(Kinematics, StraightLineAndArc)
{
  Pose2D p = ar_sim_lite::integrate_unicycle(Pose2D{0, 0, 0}, 1.0, 0.0, 2.0);
  EXPECT_NEAR(p.x, 2.0, 1e-9);
  EXPECT_NEAR(p.y, 0.0, 1e-9);

  // Quarter circle of radius 1 (v = 1, w = 1, t = pi/2): ends at (1, 1), heading +y.
  p = ar_sim_lite::integrate_unicycle(Pose2D{0, 0, 0}, 1.0, 1.0, kPi / 2.0);
  EXPECT_NEAR(p.x, 1.0, 1e-9);
  EXPECT_NEAR(p.y, 1.0, 1e-9);
  EXPECT_NEAR(p.yaw, kPi / 2.0, 1e-9);

  // Rotation in place does not translate.
  p = ar_sim_lite::integrate_unicycle(Pose2D{1, 2, 0}, 0.0, 1.0, 1.0);
  EXPECT_NEAR(p.x, 1.0, 1e-12);
  EXPECT_NEAR(p.y, 2.0, 1e-12);
}

TEST(Kinematics, SlewLimitsTheStep)
{
  EXPECT_DOUBLE_EQ(ar_sim_lite::slew(0.0, 1.0, 0.1), 0.1);
  EXPECT_DOUBLE_EQ(ar_sim_lite::slew(0.0, -1.0, 0.1), -0.1);
  EXPECT_DOUBLE_EQ(ar_sim_lite::slew(0.0, 0.05, 0.1), 0.05);
}
