#ifndef VSLAM_KEYFRAME_LOCAL_MAP_SNAPSHOT_H_
#define VSLAM_KEYFRAME_LOCAL_MAP_SNAPSHOT_H_

#include <unordered_map>

#include "extras/vslam_keyframe_localization/local_mapping_backend.h"
#include "extras/vslam_keyframe_localization/tracking_budget.h"

namespace keyframe {
struct SnapshotPoint {
  int id = -1;
  Vector3 position = Vector3::Zero();
  int canonical_id = -1;
};
struct SnapshotRequirements {
  std::vector<int> host_frames, point_ids;
};
struct SnapshotStatistics {
  size_t frames_scanned = 0, observations_scanned = 0;
  size_t frames_retained = 0, points_retained = 0;
  size_t observations_retained = 0, observations_dropped = 0;
  bool truncated = false;
  size_t quality_ranked_frames = 0;
};
// Owns all selected values. Queries are safe on any thread after publication;
// returned pointers remain valid for this snapshot's lifetime.
class LocalMapSnapshot {
 public:
  static std::shared_ptr<const LocalMapSnapshot> Create(
      LocalMapToken token, std::vector<StereoFrame> frames,
      std::vector<SnapshotPoint> points, SnapshotStatistics statistics);
  const LocalMapToken& token() const { return token_; }
  const SnapshotStatistics& statistics() const { return statistics_; }
  const std::vector<StereoFrame>& frames() const { return frames_; }
  const StereoFrame* FindFrame(int id) const;
  const SnapshotPoint* FindPoint(int id) const;
  Vector3 Point(int id) const;
  int CanonicalPoint(int id) const;

 private:
  friend class LocalMappingBackend;
  LocalMapSnapshot(LocalMapToken token, std::vector<StereoFrame> frames,
                   std::vector<SnapshotPoint> points,
                   SnapshotStatistics statistics, bool validate_measurements);
  LocalMapToken token_;
  std::vector<StereoFrame> frames_;
  std::vector<SnapshotPoint> points_;
  std::unordered_map<int, size_t> frame_indices_, point_indices_;
  SnapshotStatistics statistics_;
};
// The caller must keep the borrowed owner view and pure canonicalizer stable
// throughout selection. Only dense owner slots named by bounded requests are
// read; no selected-value API assumes dense global IDs.
std::shared_ptr<const LocalMapSnapshot> BuildLocalMapSnapshot(
    LocalMapReadView map, const LocalMapToken& token,
    const SnapshotRequirements& requirements, const TrackingBudget& budget,
    const StereoFactorFactory& factory,
    const std::function<int(int)>& canonicalize = {});
}  // namespace keyframe
#endif
