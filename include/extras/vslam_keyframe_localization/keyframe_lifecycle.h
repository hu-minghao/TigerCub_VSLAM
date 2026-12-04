#ifndef VSLAM_KEYFRAME_KEYFRAME_LIFECYCLE_H_
#define VSLAM_KEYFRAME_KEYFRAME_LIFECYCLE_H_

#include <cstddef>
#include <filesystem>
#include <fstream>
#include <functional>
#include <optional>
#include <string>

#include "extras/vslam_keyframe_localization/euroc.h"
#include "extras/vslam_keyframe_localization/local_mapping_types.h"

namespace keyframe {
class LocalMappingBackend;
enum class KeyframeLifecycleStatus {
  kNone,
  kEvaluated,
  kProtected,
  kInsufficient
};
enum class KeyframeProtection {
  kNone,
  kInitial,
  kCurrent,
  kRecent,
  kFixedBoundary,
  kAnchor,
  kExclusiveObservations,
  kNoValidBaseline
};
const char* KeyframeLifecycleStatusName(KeyframeLifecycleStatus status);
const char* KeyframeProtectionName(KeyframeProtection protection);
struct KeyframeLifecycleEvidence {
  int current = -1;
  int candidate = -1;
  LocalMapToken token;
  KeyframeLifecycleStatus status = KeyframeLifecycleStatus::kNone;
  KeyframeProtection protection = KeyframeProtection::kNone;
  size_t observations = 0, scanned_points = 0, shared_points = 0,
         redundant_points = 0, exclusive_points = 0;
  size_t observer_truncations = 0;
  size_t anchor_references = 0;
  double max_baseline_m = 0;
  double max_candidate_angle_rad = 0, max_retained_angle_rad = 0;
  bool baseline_valid = false;
  bool truncated = false;
  std::string reason;
};
struct KeyframeLifecycleStatistics {
  size_t rows = 0, evaluated = 0, protected_candidates = 0, insufficient = 0,
         retired = 0;
  size_t reclaimed_observations = 0, reclaimed_observation_bytes = 0;
};
// M5a1 read-only candidate evaluation. It never mutates the map or removes a
// keyframe; the cursor examines at most one old candidate per new keyframe.
class KeyframeLifecycleEvaluator {
 public:
  KeyframeLifecycleEvaluator(std::filesystem::path output, size_t recent_window,
                             size_t fixed_window, size_t observation_cap,
                             size_t observer_cap, size_t keyframe_observer_cap,
                             double minimum_baseline_m,
                             bool anchor_archive_only = false);
  ~KeyframeLifecycleEvaluator();
  std::optional<KeyframeLifecycleEvidence> Evaluate(
      LocalMappingBackend& backend, int current,
      const std::function<int(int)>& canonicalize = {});
  const KeyframeLifecycleStatistics& statistics() const { return statistics_; }
  void RecordRetired() { ++statistics_.retired; }
  void RecordReclaimed(size_t observations, size_t bytes) {
    statistics_.reclaimed_observations += observations;
    statistics_.reclaimed_observation_bytes += bytes;
  }

 private:
  void Write(const KeyframeLifecycleEvidence& evidence);
  std::filesystem::path output_;
  size_t recent_window_, fixed_window_, observation_cap_, observer_cap_,
      keyframe_observer_cap_;
  double minimum_baseline_m_;
  bool anchor_archive_only_;
  size_t next_candidate_ = 0;
  KeyframeLifecycleStatistics statistics_;
  std::ofstream csv_;
};

}  // namespace keyframe
#endif  // VSLAM_KEYFRAME_KEYFRAME_LIFECYCLE_H_
