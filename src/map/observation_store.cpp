#include "extras/vslam_keyframe_localization/observation_store.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

#include "extras/vslam_keyframe_localization/observation_store_internal.h"

namespace keyframe {
namespace {
void ValidateInfo(const ObservationFrameInfo& info) {
  if (info.session == 0 || info.frame_id < 0 || info.last_seq == 0 ||
      info.revision == 0) {
    throw std::invalid_argument("observation frame metadata is invalid");
  }
}

void ValidateObservation(const Observation& observation) {
  if (observation.point < 0 || !std::isfinite(observation.pixel.x) ||
      !std::isfinite(observation.pixel.y) ||
      !std::isfinite(observation.right) ||
      !std::isfinite(observation.right_y) ||
      !std::isfinite(observation.weight)) {
    throw std::invalid_argument("observation payload is invalid");
  }
}

void ValidateReplacement(const FrozenObservationFrame& previous,
                         const FrozenObservationFrame& next) {
  const ObservationFrameInfo old_info = previous.info();
  const ObservationFrameInfo new_info = next.info();
  if (old_info.keyframe != new_info.keyframe ||
      new_info.revision <= old_info.revision ||
      new_info.last_seq < old_info.last_seq) {
    throw std::invalid_argument("observation frame replacement is stale");
  }
}
}  // namespace

FrozenObservationFrame::FrozenObservationFrame(
    ObservationFrameInfo info, std::vector<Observation> observations)
    : info_(info), observations_(std::move(observations)) {
  ValidateInfo(info_);
  point_ids_.reserve(observations_.size());
  for (const Observation& observation : observations_) {
    ValidateObservation(observation);
    point_ids_.push_back(observation.point);
  }
  std::sort(point_ids_.begin(), point_ids_.end());
  point_ids_.erase(std::unique(point_ids_.begin(), point_ids_.end()),
                   point_ids_.end());
}

ObservationFrameInfo FrozenObservationFrame::info() const noexcept {
  return info_;
}

ObservationSnapshot::ObservationSnapshot(uint64_t session, uint64_t watermark)
    : session_(session), watermark_(watermark) {}

uint64_t ObservationSnapshot::session() const noexcept { return session_; }

uint64_t ObservationSnapshot::watermark() const noexcept { return watermark_; }

size_t ObservationSnapshot::frame_count() const noexcept {
  return frames_.size();
}

ObservationArchiveBuilder::ObservationArchiveBuilder(uint64_t session)
    : impl_(std::make_unique<Impl>(session)) {
  if (session == 0) {
    throw std::invalid_argument("observation archive session must be nonzero");
  }
}

ObservationArchiveBuilder::~ObservationArchiveBuilder() = default;

void ObservationArchiveBuilder::PutFrame(FrozenObservationFrame frame) {
  const ObservationFrameInfo info = frame.info();
  if (info.session != impl_->session) {
    throw std::invalid_argument(
        "observation frame session does not match archive");
  }
  const auto current = impl_->frames.find(info.frame_id);
  if (current != impl_->frames.end()) {
    ValidateReplacement(*current->second, frame);
  }
  auto replacement =
      std::make_shared<const FrozenObservationFrame>(std::move(frame));
  if (current == impl_->frames.end()) {
    impl_->frames.emplace(info.frame_id, std::move(replacement));
  } else {
    current->second = std::move(replacement);
  }
}

std::shared_ptr<const ObservationSnapshot> ObservationArchiveBuilder::Freeze(
    uint64_t watermark) const {
  auto snapshot = std::shared_ptr<ObservationSnapshot>(
      new ObservationSnapshot(impl_->session, watermark));
  for (const auto& entry : impl_->frames) {
    const auto& frame = entry.second;
    if (frame->info_.last_seq > watermark) {
      throw std::invalid_argument(
          "snapshot watermark precedes a retained frame");
    }
    snapshot->frames_.emplace(entry.first, frame);
    for (const int point_id : frame->point_ids_) {
      snapshot->postings_[point_id].push_back(entry.first);
    }
  }
  return snapshot;
}
}  // namespace keyframe
