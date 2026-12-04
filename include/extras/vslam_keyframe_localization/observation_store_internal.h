#ifndef VSLAM_EXTRAS_OBSERVATION_STORE_INTERNAL_H_
#define VSLAM_EXTRAS_OBSERVATION_STORE_INTERNAL_H_

#include <map>
#include <memory>
#include <vector>

#include "extras/vslam_keyframe_localization/observation_store.h"

namespace keyframe {
struct ObservationArchiveBuilder::Impl {
  explicit Impl(uint64_t owner_session) : session(owner_session) {}

  uint64_t session;
  std::map<int, std::shared_ptr<const FrozenObservationFrame>> frames;
};

struct ObservationOverlay::Impl {
  explicit Impl(uint64_t owner_session) : session(owner_session) {}

  uint64_t session;
  uint64_t generation = 0;
  size_t posting_entries = 0;
  std::map<int, std::shared_ptr<const FrozenObservationFrame>> frames;
  std::map<int, std::vector<int>> postings;
};
// Shared staged write storage. Replaced records and exact old/staged posting
// buffers remain here until the owning token or paired retirement lease
// releases.
struct ObservationWriteState {
  void Stage(ObservationOverlay& overlay,
             std::vector<FrozenObservationFrame>& frames);
  void Install(ObservationOverlay& overlay) noexcept;

  size_t frame_count = 0;
  size_t posting_entries = 0;
  std::vector<std::shared_ptr<const FrozenObservationFrame>> old_raw, new_raw;
  std::map<int, std::shared_ptr<const FrozenObservationFrame>> raw;
  std::map<int, std::vector<int>> posting_updates, new_postings,
      retired_postings;
};
}  // namespace keyframe

#endif  // VSLAM_EXTRAS_OBSERVATION_STORE_INTERNAL_H_
