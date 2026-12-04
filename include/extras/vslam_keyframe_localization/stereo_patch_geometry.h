#ifndef VSLAM_KEYFRAME_STEREO_PATCH_GEOMETRY_H_
#define VSLAM_KEYFRAME_STEREO_PATCH_GEOMETRY_H_
#include "extras/vslam_keyframe_localization/stereo_model_context.h"

namespace keyframe {
inline bool WarpHostRay(const StereoModelContext& context,
                        const CameraPose& relative, const Vector3& normal,
                        double plane_distance, const Vector3& ray,
                        Eigen::Vector2d& result) {
  const double range = plane_distance / normal.dot(ray);
  return std::isfinite(range) && range > 0 &&
         context.rig().ProjectLeft(relative.Transform(ray * range), result);
}

// Intersect the host bearing with a plane through the landmark. Legacy rigs
// retain the original fronto-parallel plane; wide-angle rigs use a tangent
// plane.
inline bool WarpHostPixel(const StereoModelContext& context,
                          const CameraPose& relative, const Vector3& host_point,
                          const Eigen::Vector2d& pixel,
                          Eigen::Vector2d& result) {
  Vector3 ray;
  if (!context.rig().UnprojectLeft(pixel, ray)) return false;
  const Vector3 normal = context.legacyCompatible()
                             ? Vector3::UnitZ().eval()
                             : host_point.normalized().eval();
  return WarpHostRay(context, relative, normal, normal.dot(host_point), ray,
                     result);
}
}  // namespace keyframe
#endif
