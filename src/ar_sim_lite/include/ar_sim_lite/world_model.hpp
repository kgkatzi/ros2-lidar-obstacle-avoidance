// Pure C++ 2D world model: analytic ray casting against circles / axis-aligned boxes inside a
// rectangular arena, a differential-drive kinematic model and a LaserScan-like scan synthesiser.
// No ROS dependency, so it can be unit tested and used from the closed-loop test.
#ifndef AR_SIM_LITE__WORLD_MODEL_HPP_
#define AR_SIM_LITE__WORLD_MODEL_HPP_

#include <cstddef>
#include <random>
#include <vector>

namespace ar_sim_lite
{

struct Circle {double x, y, r;};
struct Box {double xmin, ymin, xmax, ymax;};
struct Pose2D {double x{0.0}, y{0.0}, yaw{0.0};};

class World
{
public:
  /// @param arena      inner free area (walls are its boundary)
  /// @param circles    circular obstacles (cylinders)
  /// @param boxes      axis-aligned box obstacles
  World(const Box & arena, std::vector<Circle> circles, std::vector<Box> boxes);

  /// Distance along a ray from (ox, oy) with global direction `angle` [rad] to the first surface.
  /// Returns +inf if nothing is hit (cannot happen inside the arena) and 0 if the origin is
  /// inside an obstacle.
  double raycast(double ox, double oy, double angle) const;

  /// Distance from a point to the closest obstacle surface or arena wall (0 if inside/outside).
  double clearance(double x, double y) const;

  const Box & arena() const {return arena_;}
  const std::vector<Circle> & circles() const {return circles_;}
  const std::vector<Box> & boxes() const {return boxes_;}

private:
  Box arena_;
  std::vector<Circle> circles_;
  std::vector<Box> boxes_;
};

/// Configuration of the simulated 2D LiDAR (Gazebo-like conventions, see simulate_scan).
struct ScanConfig
{
  double angle_min{-3.14159265358979323846};
  double angle_max{3.14159265358979323846};
  std::size_t samples{360};
  double range_min{0.12};
  double range_max{10.0};
  double noise_stddev{0.0};          ///< Gaussian range noise [m]
  double dropout_probability{0.0};   ///< Probability that a beam is reported as NaN (invalid)
};

/// Synthesise ranges for a sensor at `sensor`. Conventions follow Gazebo's gpu_lidar / REP-117:
///   hit closer than range_min  -> -inf,   nothing within range_max -> +inf,   dropped beam -> NaN.
std::vector<float> simulate_scan(
  const World & world, const Pose2D & sensor, const ScanConfig & cfg, std::mt19937 & rng);

/// Differential-drive unicycle integration (exact arc for w != 0).
Pose2D integrate_unicycle(const Pose2D & pose, double v, double w, double dt);

/// Move towards `target` by at most `max_delta`.
double slew(double current, double target, double max_delta);

}  // namespace ar_sim_lite

#endif  // AR_SIM_LITE__WORLD_MODEL_HPP_
