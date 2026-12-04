#ifndef VSLAM_EXTRAS_STEREO_ANCHOR_H_
#define VSLAM_EXTRAS_STEREO_ANCHOR_H_
#include <unordered_map>

#include "extras/vslam_keyframe_localization/euroc.h"
namespace keyframe {
class FeatureParallelExecutor;
class LocalMapSnapshot;
struct SnapshotRequirements;
class AnchorPatchTracker {
 public:
  explicit AnchorPatchTracker(
      Camera camera, FeatureParallelExecutor* parallel = nullptr,
      std::shared_ptr<const StereoModelContext> raw_context = {})
      : camera_(camera),
        parallel_(parallel),
        raw_context_(std::move(raw_context)) {}
  void Remember(const cv::Mat& image, const StereoFrame& frame);
  void Refine(const cv::Mat& image, StereoFrame& frame,
              const std::vector<StereoFrame>& history,
              const std::vector<Landmark>& points) const;

  void Refine(const cv::Mat& image, StereoFrame& frame,
              const LocalMapSnapshot& snapshot) const;
  void Refine(const cv::Mat& image, StereoFrame& frame,
              const LocalMapSnapshot& snapshot, size_t* skipped_hosts) const;
  SnapshotRequirements Requirements(size_t max_hosts) const;

 private:
  struct Anchor {
    int frame = 0;
    cv::Point2f pixel;
    cv::Mat patch;
    std::vector<Vector3> rays;
  };
  void RefineWithLookup(
      const cv::Mat& image, StereoFrame& frame,
      const std::function<const CameraPose*(int)>& host_lookup,
      const std::function<const Vector3*(int)>& point_lookup,
      size_t* skipped_hosts) const;
  bool Align(const cv::Mat& image, const Anchor& anchor,
             const CameraPose& relative, const Vector3& host_point,
             Observation& feature) const;
  Camera camera_;
  FeatureParallelExecutor* parallel_ = nullptr;
  std::shared_ptr<const StereoModelContext> raw_context_;
  std::unordered_map<int, Anchor> anchors_;
};
}  // namespace keyframe
#endif
