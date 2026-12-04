#include <stdexcept>

#include "extras/vslam_keyframe_localization/bundle_worker.h"
#include "extras/vslam_keyframe_localization/local_mapping_backend.h"
#include "extras/vslam_keyframe_localization/stereo_map_fusion.h"
namespace keyframe {
bool LocalMappingBackend::SynchronizeLandmarkAliases(
    const StereoMapFusion& fusion) {
  CheckAvailable();
  if (pending_ || !fusion.HasAliases()) return false;
  std::vector<std::pair<size_t, size_t>> changed;
  for (size_t id = 0; id < points_.size(); ++id) {
    const auto representative =
        static_cast<size_t>(fusion.Representative(static_cast<int>(id)));
    if (representative == id) continue;
    const auto& position = points_.at(representative).position;
    if (!position.allFinite())
      throw std::invalid_argument("Non-finite landmark alias representative");
    if (points_[id].position != position)
      changed.emplace_back(id, representative);
  }
  if (changed.empty()) return false;
  for (const auto& [id, representative] : changed)
    points_[id].position = points_[representative].position;
  Advance(true);
  return true;
}

bool AcceptMapFeedback(const MapFeedbackTag& tag, const LocalMapToken& current,
                       LocalMapReadView map, std::string* reason) {
  const auto reject = [&](const char* why) {
    if (reason) *reason = why;
    return false;
  };
  if (reason) reason->clear();
  const auto& s = tag.source;
  if (!s.session || s.session != current.session ||
      s.calibration_version != current.calibration_version ||
      s.noise_version != current.noise_version)
    return reject("foreign feedback context");
  if (s.geometry_generation != current.geometry_generation)
    return reject("stale geometry generation");
  if (s.revision > current.revision) return reject("future feedback revision");
  if (tag.reference_frame != s.reference_frame ||
      tag.reference_timestamp != s.reference_timestamp)
    return reject("inconsistent feedback reference");
  if (tag.reference_frame < 0 ||
      tag.reference_frame > current.reference_frame ||
      tag.reference_timestamp > current.reference_timestamp ||
      static_cast<size_t>(tag.reference_frame) >= map.frames.size())
    return reject("future or missing feedback reference");
  const auto& f = map.frames[tag.reference_frame];
  if (f.id != tag.reference_frame || f.timestamp != tag.reference_timestamp)
    return reject("feedback reference frame/time mismatch");
  return true;
}
BundleSubmitMetrics LocalMappingBackend::ApplyBundleFeedback(
    BundleWorker& worker, bool finish) {
  CheckAvailable();
  const auto current = CurrentToken();
  BundleSubmitMetrics metrics;
  std::optional<MapFeedbackTag> accepted, observed;
  writing_ = true;
  const size_t frame_count = frames_.size(), point_count = points_.size(),
               keyframe_count = keyframes_.size();
  try {
    const auto validate = [&](const MapFeedbackTag& tag, std::string* reason) {
      observed = tag;
      if (!AcceptMapFeedback(tag, current, {frames_, points_, keyframes_},
                             reason))
        return false;
      if (last_feedback_ &&
          (tag.source.revision <= last_feedback_->source.revision ||
           tag.reference_timestamp < last_feedback_->reference_timestamp)) {
        if (reason) *reason = "duplicate or out-of-order feedback";
        return false;
      }
      accepted = tag;
      return true;
    };
    metrics = finish ? worker.FinishTagged(frames_, points_, validate)
                     : worker.ApplyTagged(frames_, points_, validate);
    if (frames_.size() != frame_count || points_.size() != point_count ||
        keyframes_.size() != keyframe_count)
      throw std::logic_error("Local BA cannot change formal map ID counts");
    // Trusted local BA introduces no observations: bindings remain immutable,
    // and only merged active frames and selected point positions need checks.
    std::vector<FrozenObservationFrame> changed_observations;
    size_t observation_count = 0;
    for (int id : metrics.merged_frame_ids) {
      const auto& frame = frames_.at(id);
      if (frame.id != id)
        throw std::logic_error("Local BA changed formal frame identity");
      ValidateFrame(frame, points_.size());
      if (!ObservationsMatch(frame)) {
        changed_observations.push_back(FreezeObservations(frame));
        observation_count += frame.observations.size();
      }
      ++metrics.validated_frames;
      metrics.validated_observations += frame.observations.size();
    }
    for (int id : metrics.merged_point_ids) {
      if (!points_.at(id).position.allFinite())
        throw std::invalid_argument("Invalid local BA map point");
      ++metrics.validated_points;
    }
    InstallObservations(std::move(changed_observations), observation_count);
    if (metrics.geometry_changed) {
      Advance(true);
      CancelInternal(
          "Map changed during pending keyframe: versioned local BA feedback");
    }
    writing_ = false;
  } catch (...) {
    failed_ = true;
    writing_ = false;
    CancelInternal("Legacy writer failed: versioned local BA feedback");
    throw;
  }
  if (metrics.applied_previous && accepted) {
    last_feedback_ = accepted;
    feedback_events_.push_back({*accepted, true, metrics.geometry_changed, {}});
  } else if (metrics.stale_rejected)
    feedback_events_.push_back({observed.value_or(MapFeedbackTag{}), false,
                                false, metrics.rejection_reason});
  return metrics;
}
std::vector<MapFeedbackEvent> LocalMappingBackend::TakeFeedbackEvents() {
  // Diagnostics remain drainable after a failed writer fences map access.
  CheckThread();
  if (writing_ || capturing_)
    throw std::logic_error("Nested local map feedback drain");
  auto events = std::move(feedback_events_);
  feedback_events_.clear();
  return events;
}
}  // namespace keyframe
