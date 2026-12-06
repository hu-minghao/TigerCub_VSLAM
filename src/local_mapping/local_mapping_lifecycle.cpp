#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

#include "tiger_vslam/cross_keyframe_landmarks.h"
#include "tiger_vslam/landmark_quality.h"
#include "tiger_vslam/local_mapping_backend.h"

namespace keyframe {
namespace {
template <class T>
void ReserveAppend(std::vector<T>& values, size_t extra) {
  const size_t needed = values.size() + extra;
  if (needed <= values.capacity()) return;
  const size_t capacity = values.capacity();
  const size_t grown =
      capacity <= values.max_size() / 2 ? capacity * 2 : values.max_size();
  values.reserve(std::max(needed, grown));
}
void ValidateSeedGeometry(const StereoSeed& seed,
                          const StereoFactorFactory& factory) {
  const bool raw = factory.kind() == StereoFactorKind::kModelPixel;
  const double range = raw ? seed.position.norm() : seed.position.z();
  if (!(range >= .3 && range <= 65))
    throw std::invalid_argument("Stereo seed range outside limits");
  Eigen::Vector2d left, right;
  if (!factory.geometry()->workingModel()->rig().ProjectLeft(seed.position,
                                                             left) ||
      !factory.geometry()->workingModel()->rig().ProjectRight(seed.position,
                                                              right))
    throw std::invalid_argument("Stereo seed outside working model");
  const auto& m = seed.measurement;
  // Rectified seeds invert disparity directly; raw seeds use the physical
  // triangulation gate, independently of noise-normalized optimizer gates.
  const double tolerance = raw ? 3.5 + 1e-6 : 1e-3;
  const double left_error =
      (left - Eigen::Vector2d(m.pixel.x, m.pixel.y)).norm();
  const double right_error =
      raw ? (right - Eigen::Vector2d(m.right, m.right_y)).norm()
          : std::abs(right.x() - m.right);
  if (!std::isfinite(left_error) || !std::isfinite(right_error) ||
      left_error > tolerance || right_error > tolerance || !(m.right >= 0) ||
      !std::isfinite(m.right_y))
    throw std::invalid_argument(
        "Stereo seed position disagrees with measurement");
}
}  // namespace
void LocalMappingBackend::Record(const KeyframeProposal& proposal,
                                 KeyframeTicket ticket, KeyframeStage stage,
                                 const std::string& reason) {
  events_.push_back({ticket, proposal.frame.id, proposal.frame.timestamp,
                     proposal.source, proposal.demand.reasons, stage, reason});
}
KeyframeAdmission LocalMappingBackend::Admit(KeyframeProposal proposal,
                                             bool allow_ancestor_source) {
  CheckAvailable();
  const KeyframeTicket ticket{owner_, ++serial_};
  // Leave room for this proposal's terminal event before reserving its slot.
  events_.reserve(events_.size() + 3);
  Record(proposal, ticket, KeyframeStage::kProposed);
  bool rebased = false;
  auto error = ValidateSource(proposal.frame, proposal.source,
                              allow_ancestor_source, &rebased);
  if (!proposal.demand.requested) error = "No keyframe demand";
  if (proposal.frame.observations.size() > max_observations_ ||
      proposal.seeds.size() >
          max_observations_ -
              std::min(max_observations_, proposal.frame.observations.size()))
    error = "Keyframe exceeds tracking observation budget";
  if (!error.empty()) {
    Record(proposal, ticket, KeyframeStage::kRejected, error);
    return {KeyframeStage::kRejected, {}, error};
  }
  if (pending_) {
    const auto stage = proposal.demand.urgent ? KeyframeStage::kRetryRequired
                                              : KeyframeStage::kDeferred;
    error = "Keyframe mapping slot busy";
    Record(proposal, ticket, stage, error);
    return {stage, {}, error};
  }
  Record(proposal, ticket, KeyframeStage::kAccepted);
  pending_ = Pending{ticket, std::move(proposal), rebased};
  return {KeyframeStage::kAccepted, ticket, {}};
}
void LocalMappingBackend::CancelInternal(const std::string& reason) {
  if (!pending_) return;
  Record(pending_->proposal, pending_->ticket, KeyframeStage::kCancelled,
         reason);
  pending_.reset();
}
bool LocalMappingBackend::Cancel(KeyframeTicket ticket,
                                 const std::string& reason) {
  CheckThread();
  if (writing_ || capturing_)
    throw std::logic_error("Nested local map cancellation");
  if (!Matches(ticket)) return false;
  CancelInternal(reason);
  return true;
}
void LocalMappingBackend::CancelPending(const std::string& reason) {
  CheckThread();
  if (writing_ || capturing_)
    throw std::logic_error("Nested local map cancellation");
  CancelInternal(reason);
}
std::vector<KeyframeEvent> LocalMappingBackend::TakeEvents() {
  CheckThread();
  if (writing_ || capturing_)
    throw std::logic_error("Nested local map event drain");
  auto result = std::move(events_);
  events_.clear();
  return result;
}
const StereoFrame& LocalMappingBackend::Process(KeyframeTicket ticket) {
  CheckAvailable();
  if (!Matches(ticket))
    throw std::invalid_argument("Unknown or foreign keyframe ticket");
  try {
    const auto& proposal = pending_->proposal;
    bool rebased = false;
    const auto error = ValidateSource(proposal.frame, proposal.source,
                                      pending_->ancestor_source, &rebased);
    if (!error.empty()) throw std::invalid_argument(error);
    StereoFrame frame = proposal.frame;
    std::vector<Landmark> promoted;
    if (proposal.seeds.size() >
        static_cast<size_t>(std::numeric_limits<int>::max()) - points_.size())
      throw std::overflow_error("Too many map landmarks");
    promoted.reserve(proposal.seeds.size());
    frame.observations.reserve(frame.observations.size() +
                               proposal.seeds.size());
    for (const auto& seed : proposal.seeds) {
      if (seed.measurement.point != -1 || seed.measurement.binding ||
          !seed.position.allFinite() || seed.position.norm() <= 0)
        throw std::invalid_argument("Invalid stereo seed");
      ValidateSeedGeometry(seed, *factory_);
      const Vector3 world = frame.pose.rotation.transpose() *
                            (seed.position - frame.pose.translation);
      if (!world.allFinite())
        throw std::invalid_argument("Invalid promoted stereo position");
      auto observation = seed.measurement;
      observation.point = static_cast<int>(points_.size() + promoted.size());
      promoted.push_back({world});
      frame.observations.push_back(std::move(observation));
    }
    frame.keyframe = true;
    frame.anchor = frame.id;
    frame.from_anchor = {};
    if (frames_.empty()) frame.status = "stereo_initialized";
    Stamp(frame, proposal.exposure_seconds);
    ValidateFrame(frame, points_.size() + promoted.size());
    const size_t first_seed = frame.observations.size() - promoted.size();
    const bool select = select_stereo_quality_ && !frames_.empty();
    std::vector<StereoSeed> accepted;
    std::vector<cv::Point2f> deferred;
    if (select) accepted.reserve(promoted.size());
    for (size_t i = 0; i < promoted.size(); ++i) {
      auto& observation = frame.observations[first_seed + i];
      if (!factory_->Valid(frame.pose, observation, promoted[i]))
        throw std::invalid_argument("Stereo seed outside observation geometry");
      if (!select) continue;
      const auto& seed = proposal.seeds[i];
      const auto quality =
          EvaluateLandmarkQuality(*factory_, observation, seed.position);
      if (!quality.available() || !quality.inlier || quality.weak_depth) {
        deferred.push_back(observation.pixel);
        continue;
      }
      const size_t offset = accepted.size();
      observation.point = static_cast<int>(points_.size() + offset);
      if (offset != i) {
        frame.observations[first_seed + offset] = std::move(observation);
        promoted[offset] = promoted[i];
      }
      accepted.push_back(seed);
    }
    if (select) {
      promoted.resize(accepted.size());
      frame.observations.resize(first_seed + accepted.size());
    }
    constexpr size_t kMinimumKeyframeSupport = 30;
    // Leave room for the temporal maintenance pass when filtering alone
    // would discard a previously viable keyframe with established tracks.
    const bool recoverable =
        select && first_seed >= 15 &&
        first_seed + proposal.seeds.size() >= kMinimumKeyframeSupport &&
        frame.observations.size() >=
            kMinimumKeyframeSupport - kCrossKeyframeBirthLimit;
    if (frame.observations.size() < kMinimumKeyframeSupport && !recoverable)
      throw InsufficientKeyframeSupport(proposal.frame.observations.size(),
                                        promoted.size());
    // All throwing preparation and allocation precedes installation. Stable IDs
    // and move-only frame storage make the reserved append itself nonthrowing.
    auto origins = LandmarkManager::PreparePromotion(
        select ? accepted : proposal.seeds, frame, factory_->kind());
    const size_t observation_count = frame.observations.size();
    std::vector<FrozenObservationFrame> observation_records;
    observation_records.push_back(FreezeObservations(frame));
    PreparedObservationWrite prepared(observations_,
                                      std::move(observation_records));
    landmarks_.ReserveAppend(promoted.size());
    ReserveAppend(points_, promoted.size());
    ReserveAppend(frames_, 1);
    ReserveAppend(keyframes_, 1);
    if (track_anchor_references_) ReserveAppend(anchor_references_, 1);
    events_.reserve(events_.size() + 1);
    KeyframeEvent terminal{ticket,
                           frame.id,
                           frame.timestamp,
                           proposal.source,
                           proposal.demand.reasons,
                           KeyframeStage::kProcessed,
                           {}};
    prepared.Commit();
    points_.insert(points_.end(), promoted.begin(), promoted.end());
    landmarks_.InstallAppend(std::move(origins));
    keyframes_.push_back(frame.id);
    frames_.push_back(std::move(frame));
    deferred_stereo_pixels_.swap(deferred);
    if (track_anchor_references_) anchor_references_.resize(frames_.size(), 0);
    RecordObservationUpdate(1, observation_count);
    Advance(false);
    if (rebased) ++old_snapshot_commits_;
    pending_.reset();
    events_.push_back(std::move(terminal));
    return frames_.back();
  } catch (const std::exception& e) {
    CancelInternal(e.what());
    throw;
  } catch (...) {
    CancelInternal("Keyframe processing failed");
    throw;
  }
}
}  // namespace keyframe
