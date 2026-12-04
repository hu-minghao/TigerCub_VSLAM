#ifndef VSLAM_EXTRAS_PREPARED_MAP_WRITE_INTERNAL_H_
#define VSLAM_EXTRAS_PREPARED_MAP_WRITE_INTERNAL_H_

#include <map>
#include <thread>

#include "extras/vslam_keyframe_localization/observation_store_internal.h"
#include "extras/vslam_keyframe_localization/prepared_map_write.h"

namespace keyframe {
struct LocalMapWriteLease::Impl {
  uint64_t sequence = 0;
  MapCoordinateEpoch epoch;
  size_t point_count = 0, frame_count = 0, observation_count = 0;
  std::vector<std::shared_ptr<const GeometryPointRecord>> old_points,
      new_points;
  std::vector<std::shared_ptr<const GeometryFrameRecord>> old_frames,
      new_frames;
  std::map<int, std::shared_ptr<const GeometryPointRecord>> points;
  std::map<int, std::shared_ptr<const GeometryFrameRecord>> frames;
  ObservationWriteState observations;
};
struct PreparedMapWrite::Impl {
  GeometryOverlay* geometry = nullptr;
  ObservationOverlay* observations = nullptr;
  uint64_t geometry_generation = 0, observation_generation = 0;
  std::thread::id owner_thread;
  std::shared_ptr<LocalMapWriteLease> lease;
  bool closed = false;
};
}  // namespace keyframe
#endif  // VSLAM_EXTRAS_PREPARED_MAP_WRITE_INTERNAL_H_
