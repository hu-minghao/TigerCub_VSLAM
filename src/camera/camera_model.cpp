#include "extras/vslam_keyframe_localization/camera_model.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "extras/vslam_keyframe_localization/fisheye/camera_model.h"
#include "extras/vslam_keyframe_localization/pinhole_camera.h"
namespace keyframe {
std::shared_ptr<const CameraModel> MakeCameraModel(const CameraCalibration& c) {
  if (c.width <= 0 || c.height <= 0 || c.intrinsics.size() != 4 ||
      !(c.intrinsics[0] > 0) || !(c.intrinsics[1] > 0))
    throw std::invalid_argument("invalid camera calibration");
  for (double v : c.intrinsics)
    if (!std::isfinite(v)) throw std::invalid_argument("nonfinite intrinsics");
  for (double v : c.distortion)
    if (!std::isfinite(v)) throw std::invalid_argument("nonfinite distortion");
  if (c.projection == CameraProjection::kPinhole && c.distortion.empty())
    return std::make_shared<PinholeCamera>(c);
  if (c.projection == CameraProjection::kRadTan && c.distortion.size() == 4) {
    if (std::all_of(c.distortion.begin(), c.distortion.end(),
                    [](double v) { return v == 0; })) {
      auto normalized = c;
      normalized.projection = CameraProjection::kPinhole;
      normalized.distortion.clear();
      return std::make_shared<PinholeCamera>(normalized);
    }
    return std::make_shared<PinholeCamera>(c);
  }
  if (c.projection == CameraProjection::kKannalaBrandt4 &&
      c.distortion.size() == 4) {
    auto& i = c.intrinsics;
    auto& k = c.distortion;
    return std::make_shared<fisheye::KannalaBrandt4>(
        fisheye::KannalaBrandt4::Params{i[0], i[1], i[2], i[3], k[0], k[1],
                                        k[2], k[3], c.width, c.height});
  }
  throw std::invalid_argument("unsupported camera calibration");
}
}  // namespace keyframe
