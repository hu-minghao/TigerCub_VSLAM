#include <stdexcept>

#include "extras/vslam_keyframe_localization/prepared_map_write_internal.h"

namespace keyframe {
void PreparedMapWrite::StageObservations(LocalMapWriteBatch& batch) {
  auto& s = *impl_->lease->impl_;
  for (const auto& frame : batch.observation_frames) {
    const auto info = frame.info();
    if (info.session != s.epoch.session || info.last_seq != s.sequence)
      throw std::invalid_argument("Observation batch metadata mismatch");
  }
  s.observations.Stage(*impl_->observations, batch.observation_frames);
}

void PreparedMapWrite::InstallObservations() noexcept {
  impl_->lease->impl_->observations.Install(*impl_->observations);
}
}  // namespace keyframe
