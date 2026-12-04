#ifndef VSLAM_KEYFRAME_MAPPING_CORRECTION_H_
#define VSLAM_KEYFRAME_MAPPING_CORRECTION_H_

#include <cstdint>

namespace keyframe {
// Value describing corrections applied to the committed map. Counters are
// deltas across the frame transaction, so the frontend can publish correction
// state without reading worker-owned objects.
struct MappingCorrection {
  bool applied = false;
  uint64_t epoch = 0;
  int global_loop_closures = 0;
};
}  // namespace keyframe
#endif  // VSLAM_KEYFRAME_MAPPING_CORRECTION_H_
