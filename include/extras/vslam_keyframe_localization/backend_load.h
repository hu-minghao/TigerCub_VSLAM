#ifndef VSLAM_EXTRAS_KEYFRAME_LOCALIZATION_BACKEND_LOAD_H_
#define VSLAM_EXTRAS_KEYFRAME_LOCALIZATION_BACKEND_LOAD_H_

#include <chrono>
#include <cstddef>
#include <optional>

#include "extras/vslam_keyframe_localization/local_bundle_budget.h"

namespace keyframe {

struct BundleLoadCompletion {
  // Worker wall duration, including failed execution and solver preparation.
  // This differs from the solver's internal solve-only timing.
  double solve_ms = 0;
  // iterations is the configured limit, not the number actually executed.
  LocalBaStatistics selection;
  bool usable = false;
};

struct BundleLoadSnapshot {
  std::chrono::steady_clock::time_point sampled_at;
  size_t queued = 0, running = 0, result_ready = 0;
  bool stopping = false, submission_available = false;
  // Retained through completion until the result is consumed or rejected.
  std::optional<double> oldest_job_age_ms;
  std::optional<BundleLoadCompletion> last_completed;
};

enum class BackendOptimizationMode { kDisabled, kBackground, kSynchronous };

struct BackendLoadFeedback {
  BackendOptimizationMode mode = BackendOptimizationMode::kDisabled;
  int frame = -1;
  std::chrono::steady_clock::time_point refreshed_at;
  std::optional<BundleLoadSnapshot> worker;
};

}  // namespace keyframe

#endif  // VSLAM_EXTRAS_KEYFRAME_LOCALIZATION_BACKEND_LOAD_H_
