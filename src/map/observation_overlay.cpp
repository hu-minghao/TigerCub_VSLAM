#include <memory>
#include <stdexcept>
#include <utility>
#include <vector>

#include "extras/vslam_keyframe_localization/observation_store.h"
#include "extras/vslam_keyframe_localization/observation_store_internal.h"

namespace keyframe {
ObservationOverlay::ObservationOverlay(uint64_t session)
    : impl_(std::make_unique<Impl>(session)) {
  if (session == 0) {
    throw std::invalid_argument("observation overlay session must be nonzero");
  }
}

ObservationOverlay::~ObservationOverlay() = default;

void ObservationOverlay::PutFrame(FrozenObservationFrame frame) {
  std::vector<FrozenObservationFrame> frames;
  frames.push_back(std::move(frame));
  PreparedObservationWrite(*this, std::move(frames)).Commit();
}

uint64_t ObservationOverlay::session() const noexcept { return impl_->session; }

uint64_t ObservationOverlay::generation() const noexcept {
  return impl_->generation;
}

size_t ObservationOverlay::retained_frame_count() const noexcept {
  return impl_->frames.size();
}

size_t ObservationOverlay::posting_entry_count() const noexcept {
  return impl_->posting_entries;
}
}  // namespace keyframe
