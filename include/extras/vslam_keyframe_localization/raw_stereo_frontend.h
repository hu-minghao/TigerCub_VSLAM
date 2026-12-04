#ifndef VSLAM_KEYFRAME_RAW_STEREO_FRONTEND_H_
#define VSLAM_KEYFRAME_RAW_STEREO_FRONTEND_H_
#include "extras/vslam_keyframe_localization/euroc.h"
namespace keyframe {
// Geometry authority for explicitly selected raw sensor pixels.
class RawStereoFrontend {
 public:
  RawStereoFrontend(std::shared_ptr<const StereoModelContext> context,
                    bool photometric_stereo, FeatureParallelExecutor* parallel)
      : context_(std::move(context)),
        photometric_stereo_(photometric_stereo),
        parallel_(parallel) {}
  std::vector<Observation> Track(const cv::Mat& previous,
                                 const cv::Mat& current,
                                 const std::vector<Observation>& features,
                                 double previous_over_current_gain) const;
  void MatchStereo(const StereoImages& images,
                   std::vector<Observation>& features,
                   bool refine = true) const;
  void MatchStereo(StereoLkPyramids& stereo_flow,
                   std::vector<Observation>& features,
                   bool refine = true) const;
  std::vector<StereoSeed> PrepareSeeds(const StereoImages& images,
                                       const StereoFrame& frame,
                                       int target) const;
  std::vector<StereoSeed> PrepareSeeds(StereoLkPyramids& stereo_flow,
                                       const StereoFrame& frame,
                                       int target) const;

 private:
  void MatchStereoAndTriangulate(StereoLkPyramids& stereo_flow,
                                 std::vector<Observation>& features,
                                 bool refine,
                                 std::vector<Vector3>* points) const;

  std::shared_ptr<const StereoModelContext> context_;
  bool photometric_stereo_;
  FeatureParallelExecutor* parallel_;
};
}  // namespace keyframe
#endif
