#include "extras/vslam_keyframe_localization/local_map_snapshot.h"

#include <stdexcept>
#include <utility>

namespace keyframe {
std::shared_ptr<const LocalMapSnapshot> LocalMapSnapshot::Create(
    LocalMapToken token, std::vector<StereoFrame> frames,
    std::vector<SnapshotPoint> points, SnapshotStatistics statistics) {
  return std::shared_ptr<const LocalMapSnapshot>(
      new LocalMapSnapshot(std::move(token), std::move(frames),
                           std::move(points), statistics, true));
}
LocalMapSnapshot::LocalMapSnapshot(LocalMapToken token,
                                   std::vector<StereoFrame> frames,
                                   std::vector<SnapshotPoint> points,
                                   SnapshotStatistics statistics,
                                   bool validate_measurements)
    : token_(std::move(token)),
      frames_(std::move(frames)),
      points_(std::move(points)),
      statistics_(statistics) {
  if (!token_.session || token_.calibration_version.empty() ||
      token_.noise_version.empty() || token_.reference_frame < -1 ||
      token_.reference_timestamp < 0 ||
      (token_.reference_frame == -1 && token_.reference_timestamp != 0))
    throw std::invalid_argument("Invalid snapshot context token");
  frame_indices_.reserve(frames_.size());
  point_indices_.reserve(points_.size());
  for (size_t i = 0; i < points_.size(); ++i) {
    auto& point = points_[i];
    if (point.id < 0 || point.canonical_id < -1 ||
        !point.position.allFinite() ||
        !point_indices_.emplace(point.id, i).second)
      throw std::invalid_argument("Invalid or duplicate snapshot point");
    if (point.canonical_id == -1) point.canonical_id = point.id;
  }
  for (const auto& point : points_) {
    const auto* target = FindPoint(point.canonical_id);
    if (!target || target->canonical_id != target->id ||
        !point.position.isApprox(target->position, 0))
      throw std::invalid_argument("Missing or inconsistent canonical point");
  }
  statistics_.observations_retained = 0;
  for (size_t i = 0; i < frames_.size(); ++i) {
    const auto& frame = frames_[i];
    if (frame.id < 0 || frame.id > token_.reference_frame ||
        frame.timestamp < 0 || frame.timestamp > token_.reference_timestamp ||
        !frame.pose.rotation.allFinite() ||
        !frame.pose.translation.allFinite() ||
        !frame.from_anchor.rotation.allFinite() ||
        !frame.from_anchor.translation.allFinite() ||
        !frame_indices_.emplace(frame.id, i).second)
      throw std::invalid_argument("Invalid or duplicate snapshot frame");
    for (const auto& observation : frame.observations) {
      if (!FindPoint(observation.point) || !observation.binding)
        throw std::invalid_argument("Missing snapshot observation context");
      if (validate_measurements) ValidateObservationMeasurement(observation);
      const auto& binding = *observation.binding;
      if (binding.session != token_.session || binding.frame != frame.id ||
          binding.timestamp != frame.timestamp || !binding.geometry ||
          !binding.noise ||
          binding.geometry->left().workingCalibrationVersion() !=
              token_.calibration_version ||
          binding.noise->version() != token_.noise_version)
        throw std::invalid_argument("Snapshot observation context mismatch");
    }
    statistics_.observations_retained += frame.observations.size();
  }
  if (token_.reference_frame >= 0) {
    const auto* reference = FindFrame(token_.reference_frame);
    if (!reference || reference->timestamp != token_.reference_timestamp)
      throw std::invalid_argument("Missing snapshot reference frame");
  }
  statistics_.frames_retained = frames_.size();
  statistics_.points_retained = points_.size();
}
const StereoFrame* LocalMapSnapshot::FindFrame(int id) const {
  const auto found = frame_indices_.find(id);
  return found == frame_indices_.end() ? nullptr : &frames_[found->second];
}
const SnapshotPoint* LocalMapSnapshot::FindPoint(int id) const {
  const auto found = point_indices_.find(id);
  return found == point_indices_.end() ? nullptr : &points_[found->second];
}
Vector3 LocalMapSnapshot::Point(int id) const {
  const auto* point = FindPoint(id);
  if (!point) throw std::out_of_range("Snapshot point is missing");
  return point->position;
}
int LocalMapSnapshot::CanonicalPoint(int id) const {
  const auto* point = FindPoint(id);
  if (!point) throw std::out_of_range("Snapshot canonical point is missing");
  return point->canonical_id;
}
}  // namespace keyframe
