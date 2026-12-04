#include "01_geometry.h"

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <random>
#include <stdexcept>
namespace parallax_observation {
Camera make_camera(const Pose& p) {
  const auto rad = [](double degrees) { return degrees * kPi / 180.0; };
  const Eigen::Matrix3d rotation =
      (Eigen::AngleAxisd(rad(p.yaw), Vec3::UnitY()) *
       Eigen::AngleAxisd(rad(p.pitch), Vec3::UnitX()) *
       Eigen::AngleAxisd(rad(p.roll), Vec3::UnitZ()))
          .toRotationMatrix();
  return {{p.tx, p.ty, p.tz}, rotation};
}
Camera make_paired_camera(const Camera& reference, const Pose& relative) {
  const Camera offset = make_camera(relative);
  return {reference.center + reference.Rwc * offset.center,
          reference.Rwc * offset.Rwc};
}
Vec3 camera_to_world(const Camera& c, const Vec3& p) {
  return c.center + c.Rwc * p;
}
bool project(const Vec3& world, const Camera& c, const Intrinsics& k, double& u,
             double& v, double& depth) {
  const Vec3 p = c.Rwc.transpose() * (world - c.center);
  depth = p.z();
  if (depth <= 0) return false;
  u = k.fx * p.x() / depth + k.cx;
  v = k.fy * p.y() / depth + k.cy;
  return u >= 0 && u < k.width && v >= 0 && v < k.height;
}
void validate_point_count(int count) {
  if (count < 1 || count > kMaxPointCount)
    throw std::invalid_argument("Point count must be in [1,10000]");
}
std::vector<Pose> initial_poses() {
  const std::array<Vec3, 5> centers = {Vec3(-1.20, 0, 0), Vec3(-.60, -.12, .08),
                                       Vec3(0, .08, 0), Vec3(.65, -.08, .1),
                                       Vec3(1.30, .05, 0)};
  const std::array<double, 5> yaw = {-.14, -.07, 0, .07, .14};
  const std::array<double, 5> roll_deg = {.20, -.15, .12, -.18, .22};
  const std::array<double, 5> pitch_deg = {.10, -.08, .10, -.10, .12};
  std::vector<Pose> poses;
  for (size_t i = 0; i < 5; ++i) {
    poses.push_back({centers[i].x(), centers[i].y(), centers[i].z(),
                     roll_deg[i], pitch_deg[i], yaw[i] * 180 / kPi});
  }
  return poses;
}
std::vector<Vec3> generate_points(int count, const std::vector<Camera>& cameras,
                                  const Intrinsics& k) {
  validate_point_count(count);
  if (cameras.size() != 5)
    throw std::invalid_argument(
        "Point generation requires five sampling cameras");
  std::mt19937 rng(42);
  std::uniform_real_distribution<double> z_close(1.0, 2.0), z_medium(2.2, 4.0),
      z_far(6.0, 11.0);
  std::vector<Vec3> points;
  points.reserve(count);
  // Allocate all requested points by largest remainder. The default scene
  // keeps the original 30/25/25/20 visibility groups and random sequence.
  const std::array<int, 4> weights = {30, 25, 25, 20};
  std::array<int, 4> group_sizes{}, remainders{};
  int allocated = 0;
  for (int group = 0; group < 4; ++group) {
    group_sizes[group] = count * weights[group] / 100;
    remainders[group] = count * weights[group] % 100;
    allocated += group_sizes[group];
  }
  while (allocated < count) {
    const auto largest = std::max_element(remainders.begin(), remainders.end());
    ++group_sizes[std::distance(remainders.begin(), largest)];
    *largest = -1;
    ++allocated;
  }
  for (int group = 0; group < 4; ++group) {
    for (int accepted = 0, attempts = 0; accepted < group_sizes[group];) {
      if (++attempts > 50000)
        throw std::runtime_error(
            "Cannot sample the requested visibility group");
      const size_t depth_layer = points.size() % 3;
      const double depth =
          depth_layer == 0 ? z_close(rng)
                           : (depth_layer == 1 ? z_medium(rng) : z_far(rng));
      // Include the camera trajectory in the sampling extent.  At
      // 1--2 m, sampling only around x=0 cannot create close points
      // that first enter the field of view of the later cameras.
      std::uniform_real_distribution<double> x(-1.8 - .72 * depth,
                                               1.8 + .72 * depth);
      std::uniform_real_distribution<double> y(-.6 - .42 * depth,
                                               .6 + .42 * depth);
      const Vec3 candidate(x(rng), y(rng), depth);
      std::array<bool, 5> seen{};
      for (size_t i = 0; i < cameras.size(); ++i) {
        double u, v, depth;
        seen[i] = project(candidate, cameras[i], k, u, v, depth);
      }
      const bool initial = seen[0] && seen[1];
      const bool second = seen[1] && seen[2] && !seen[0];
      const bool third = seen[2] && seen[3] && !seen[0] && !seen[1];
      const bool fourth =
          seen[3] && seen[4] && !seen[0] && !seen[1] && !seen[2];
      if ((group == 0 && initial) || (group == 1 && second) ||
          (group == 2 && third) || (group == 3 && fourth)) {
        points.push_back(candidate);
        ++accepted;
        attempts = 0;
      }
    }
  }
  return points;
}
}  // namespace parallax_observation
