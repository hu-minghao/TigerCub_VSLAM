#ifndef TIGER_VSLAM_STEREO_TRIANGULATION_H_
#define TIGER_VSLAM_STEREO_TRIANGULATION_H_
#include "tiger_vslam/euroc.h"
namespace keyframe {
// Metric reprojection least squares across all recent left/right observations.
bool Retriangulate(const Camera& camera, const std::vector<StereoFrame>& frames,
                   std::vector<Landmark>& points, int begin);
}  // namespace keyframe
#endif
