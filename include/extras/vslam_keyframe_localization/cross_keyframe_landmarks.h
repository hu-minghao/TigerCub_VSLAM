#ifndef VSLAM_KEYFRAME_CROSS_KEYFRAME_LANDMARKS_H_
#define VSLAM_KEYFRAME_CROSS_KEYFRAME_LANDMARKS_H_

#include <cstdint>
#include <deque>
#include <optional>

#include "extras/vslam_keyframe_localization/euroc.h"

namespace keyframe {
class StereoFactorFactory;

inline constexpr int64_t kCrossKeyframeMaxHostAgeNs = 4000000000LL;

struct CrossKeyframeMatch {
  int host = -1;
  cv::Point2f host_pixel{}, current_pixel{};
};

struct CrossKeyframeLink {
  int host = -1;
  int point = -1;
  cv::Point2f current_pixel{};
};

struct CrossKeyframeGeometry {
  Vector3 world;
  double relative_sigma;
  double parallax_radians;
};

std::optional<CrossKeyframeGeometry> TriangulateCrossKeyframe(
    const StereoFactorFactory& factory, const CameraPose& host,
    const CameraPose& current, cv::Point2f host_pixel,
    cv::Point2f current_pixel);

struct CrossKeyframeStatistics {
  size_t candidate_hosts = 0, neighborhood_scans = 0;
  size_t attempted = 0, matched = 0, triangulated = 0, host_cursor = 0;
  size_t point_scans = 0;
  bool budget_exhausted = false;
};

class CrossKeyframeTracker {
 public:
  void Remember(const cv::Mat& gray, const StereoFrame& committed);
  std::vector<CrossKeyframeMatch> Propose(
      const cv::Mat& current_gray, const StereoFrame& current,
      const std::vector<StereoFrame>& frames,
      const std::vector<Landmark>& points, const StereoFactorFactory& factory);
  const CrossKeyframeStatistics& statistics() const { return statistics_; }
  std::vector<CrossKeyframeLink> ProposeLinks(
      const cv::Mat& current_gray, const StereoFrame& current,
      const std::vector<StereoFrame>& frames,
      const std::vector<Landmark>& points, const StereoFactorFactory& factory);
  const CrossKeyframeStatistics& link_statistics() const {
    return link_statistics_;
  }

 private:
  struct CachedKeyframe {
    int id;
    cv::Mat gray;
    std::vector<cv::Point2f> corners;
  };
  const CachedKeyframe& Cached(int id) const;
  std::vector<int> RankHosts(const cv::Mat& current_gray,
                             const StereoFrame& current,
                             const std::vector<StereoFrame>& frames,
                             const std::vector<Landmark>& points,
                             CrossKeyframeStatistics& statistics) const;
  std::deque<CachedKeyframe> cache_;
  CrossKeyframeStatistics statistics_, link_statistics_;
};
}  // namespace keyframe
#endif  // VSLAM_KEYFRAME_CROSS_KEYFRAME_LANDMARKS_H_
