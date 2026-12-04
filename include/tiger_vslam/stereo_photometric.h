#ifndef TIGER_VSLAM_STEREO_PHOTOMETRIC_H_
#define TIGER_VSLAM_STEREO_PHOTOMETRIC_H_
#include "tiger_vslam/euroc.h"
namespace keyframe {
// Local planar stereo warp, affine brightness, robust subpixel alignment.
class StereoPhotometricRefiner {
 public:
  bool Refine(const StereoImages& images, const cv::Point2f& left,
              cv::Point2f& right, bool model_pixels = false) const;
};
}  // namespace keyframe
#endif
