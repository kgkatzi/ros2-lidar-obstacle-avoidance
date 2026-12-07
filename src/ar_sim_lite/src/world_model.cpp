#include "ar_sim_lite/world_model.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace ar_sim_lite
{

namespace
{
constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr double kEps = 1e-12;

bool inside_box(const Box & b, double x, double y)
{
  return x >= b.xmin && x <= b.xmax && y >= b.ymin && y <= b.ymax;
}

// Ray vs. axis-aligned box (slab method). Returns hit distance, or +inf for a miss.
// The origin is assumed to be outside the box (checked by the caller).
double ray_box(const Box & b, double ox, double oy, double dx, double dy)
{
  double t_min = -kInf;
  double t_max = kInf;

  const double lo[2] = {b.xmin, b.ymin};
  const double hi[2] = {b.xmax, b.ymax};
  const double o[2] = {ox, oy};
  const double d[2] = {dx, dy};

  for (int i = 0; i < 2; ++i) {
    if (std::fabs(d[i]) < kEps) {
      if (o[i] < lo[i] || o[i] > hi[i]) {return kInf;}
    } else {
      double t1 = (lo[i] - o[i]) / d[i];
      double t2 = (hi[i] - o[i]) / d[i];
      if (t1 > t2) {std::swap(t1, t2);}
      t_min = std::max(t_min, t1);
      t_max = std::min(t_max, t2);
      if (t_min > t_max) {return kInf;}
    }
  }
  if (t_max < 0.0) {return kInf;}
  return t_min >= 0.0 ? t_min : kInf;
}
}  // namespace

World::World(const Box & arena, std::vector<Circle> circles, std::vector<Box> boxes)
: arena_(arena), circles_(std::move(circles)), boxes_(std::move(boxes)) {}

double World::raycast(double ox, double oy, double angle) const
{
  const double dx = std::cos(angle);
  const double dy = std::sin(angle);

  if (!inside_box(arena_, ox, oy)) {return 0.0;}

  // Arena walls (we are inside the arena, so exactly one exit distance per axis).
  double best = kInf;
  if (dx > kEps) {best = std::min(best, (arena_.xmax - ox) / dx);}
  if (dx < -kEps) {best = std::min(best, (arena_.xmin - ox) / dx);}
  if (dy > kEps) {best = std::min(best, (arena_.ymax - oy) / dy);}
  if (dy < -kEps) {best = std::min(best, (arena_.ymin - oy) / dy);}

  for (const auto & c : circles_) {
    const double ocx = ox - c.x;
    const double ocy = oy - c.y;
    const double cc = ocx * ocx + ocy * ocy - c.r * c.r;
    if (cc <= 0.0) {return 0.0;}  // origin inside obstacle
    const double b = ocx * dx + ocy * dy;
    const double disc = b * b - cc;
    if (disc < 0.0) {continue;}
    const double t = -b - std::sqrt(disc);
    if (t >= 0.0) {best = std::min(best, t);}
  }

  for (const auto & b : boxes_) {
    if (inside_box(b, ox, oy)) {return 0.0;}
    best = std::min(best, ray_box(b, ox, oy, dx, dy));
  }
  return std::max(best, 0.0);
}

double World::clearance(double x, double y) const
{
  double best = std::min(
    std::min(x - arena_.xmin, arena_.xmax - x),
    std::min(y - arena_.ymin, arena_.ymax - y));
  for (const auto & c : circles_) {
    best = std::min(best, std::hypot(x - c.x, y - c.y) - c.r);
  }
  for (const auto & b : boxes_) {
    const double dx = std::max(std::max(b.xmin - x, 0.0), x - b.xmax);
    const double dy = std::max(std::max(b.ymin - y, 0.0), y - b.ymax);
    best = std::min(best, std::hypot(dx, dy));
  }
  return std::max(best, 0.0);
}

std::vector<float> simulate_scan(
  const World & world, const Pose2D & sensor, const ScanConfig & cfg, std::mt19937 & rng)
{
  std::vector<float> ranges;
  ranges.reserve(cfg.samples);
  const double increment = cfg.samples > 1 ?
    (cfg.angle_max - cfg.angle_min) / static_cast<double>(cfg.samples - 1) : 0.0;

  std::normal_distribution<double> noise(0.0, cfg.noise_stddev > 0.0 ? cfg.noise_stddev : 1.0);
  std::uniform_real_distribution<double> uniform(0.0, 1.0);

  for (std::size_t i = 0; i < cfg.samples; ++i) {
    if (cfg.dropout_probability > 0.0 && uniform(rng) < cfg.dropout_probability) {
      ranges.push_back(std::numeric_limits<float>::quiet_NaN());
      continue;
    }
    const double a = cfg.angle_min + static_cast<double>(i) * increment;
    double r = world.raycast(sensor.x, sensor.y, sensor.yaw + a);
    if (r < cfg.range_min) {
      ranges.push_back(-std::numeric_limits<float>::infinity());
    } else if (r > cfg.range_max) {
      ranges.push_back(std::numeric_limits<float>::infinity());
    } else {
      if (cfg.noise_stddev > 0.0) {r += noise(rng);}
      ranges.push_back(static_cast<float>(std::min(std::max(r, cfg.range_min), cfg.range_max)));
    }
  }
  return ranges;
}

Pose2D integrate_unicycle(const Pose2D & pose, double v, double w, double dt)
{
  Pose2D out = pose;
  if (std::fabs(w) < 1e-9) {
    out.x += v * dt * std::cos(pose.yaw);
    out.y += v * dt * std::sin(pose.yaw);
  } else {
    const double yaw_new = pose.yaw + w * dt;
    out.x += (v / w) * (std::sin(yaw_new) - std::sin(pose.yaw));
    out.y += (v / w) * (-std::cos(yaw_new) + std::cos(pose.yaw));
    out.yaw = yaw_new;
  }
  out.yaw = std::atan2(std::sin(out.yaw), std::cos(out.yaw));
  return out;
}

double slew(double current, double target, double max_delta)
{
  const double delta = target - current;
  if (delta > max_delta) {return current + max_delta;}
  if (delta < -max_delta) {return current - max_delta;}
  return target;
}

}  // namespace ar_sim_lite
