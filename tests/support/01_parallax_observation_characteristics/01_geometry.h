#ifndef VSLAM_PARALLAX_GEOMETRY_H_
#define VSLAM_PARALLAX_GEOMETRY_H_
#include <Eigen/Core>
#include <vector>
namespace parallax_observation {
using Vec3 = Eigen::Vector3d;
constexpr double kPi = 3.14159265358979323846;
struct Intrinsics {
  double fx = 500, fy = 500, cx = 320, cy = 240;
  int width = 640, height = 480;
};
struct Pose {
  double tx, ty, tz, roll, pitch, yaw;
};  // Angles in degrees.
struct Camera {
  Vec3 center;
  Eigen::Matrix3d Rwc;
};
constexpr int kDefaultPointCount = 100;
constexpr int kMaxPointCount = 10000;
void validate_point_count(int count);
std::vector<Pose> initial_poses();
Camera make_camera(const Pose& p);
Camera make_paired_camera(const Camera& reference, const Pose& relative);
Vec3 camera_to_world(const Camera& camera, const Vec3& point);
bool project(const Vec3& world, const Camera& camera, const Intrinsics& k,
             double& u, double& v, double& depth);
std::vector<Vec3> generate_points(int count, const std::vector<Camera>& cameras,
                                  const Intrinsics& k);
}  // namespace parallax_observation
#endif
