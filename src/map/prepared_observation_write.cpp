#include <limits>
#include <stdexcept>
#include <thread>

#include "extras/vslam_keyframe_localization/observation_store_internal.h"

namespace keyframe {
struct PreparedObservationWrite::Impl {
  ObservationOverlay* overlay = nullptr;
  uint64_t generation = 0;
  std::thread::id owner_thread = std::this_thread::get_id();
  bool closed = false;
  ObservationWriteState staged;
};

PreparedObservationWrite::PreparedObservationWrite(
    ObservationOverlay& overlay, std::vector<FrozenObservationFrame> frames)
    : impl_(std::make_unique<Impl>()) {
  impl_->overlay = &overlay;
  impl_->generation = overlay.generation();
  if (frames.empty())
    throw std::invalid_argument("Observation batch must be nonempty");
  if (impl_->generation == std::numeric_limits<uint64_t>::max())
    throw std::overflow_error("Observation generation exhausted");
  impl_->staged.Stage(overlay, frames);
}

PreparedObservationWrite::~PreparedObservationWrite() = default;

void PreparedObservationWrite::Validate() const {
  if (impl_->closed)
    throw std::logic_error("Observation write token is closed");
  if (std::this_thread::get_id() != impl_->owner_thread)
    throw std::logic_error("Observation write used off preparing thread");
  if (impl_->overlay->generation() != impl_->generation)
    throw std::logic_error("Observation write boundary is stale");
}

void PreparedObservationWrite::Commit() {
  Validate();
  impl_->staged.Install(*impl_->overlay);
  impl_->closed = true;
}
}  // namespace keyframe
