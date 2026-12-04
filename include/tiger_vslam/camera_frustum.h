#ifndef TIGER_VSLAM_CAMERA_FRUSTUM_H_
#define TIGER_VSLAM_CAMERA_FRUSTUM_H_

#include <array>

namespace keyframe {

// Optical coordinates: x points right, y points down, z points forward.
using CameraFrustumPoints = std::array<std::array<double, 3>, 4>;
inline constexpr CameraFrustumPoints kCameraFrustumFront{
    {{-1, -.7, 1.6}, {1, -.7, 1.6}, {1, .7, 1.6}, {-1, .7, 1.6}}};
inline constexpr CameraFrustumPoints kCameraFrustumTopLeft{{{-.78, -.53, 1.6},
                                                            {-.42, -.53, 1.6},
                                                            {-.42, -.17, 1.6},
                                                            {-.78, -.17, 1.6}}};
}  // namespace keyframe

#endif
