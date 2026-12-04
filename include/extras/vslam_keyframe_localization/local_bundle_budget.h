#ifndef VSLAM_KEYFRAME_LOCAL_BUNDLE_BUDGET_H_
#define VSLAM_KEYFRAME_LOCAL_BUNDLE_BUDGET_H_
#include "extras/vslam_keyframe_localization/bundle_solver.h"
#include "extras/vslam_keyframe_localization/tracking_budget.h"
namespace keyframe {
class JointStereoOptimizer;
struct LocalBaStatistics {
  LocalBaNeighborhood neighborhood = LocalBaNeighborhood::kLegacy;
  size_t candidate_frames = 0, candidate_scans = 0, active_scans = 0,
         historical_scans = 0, historical_observations = 0,
         historical_shared_points = 0;
  bool candidate_scan_truncated = false, no_historical_constraint = false;
  double selection_ms = 0;
  size_t active_frames = 0, fixed_frames = 0, ordinary_frames = 0;
  // scanned_frames includes selected slots plus bounded dense tail candidates.
  size_t points = 0, observations = 0, scanned_frames = 0,
         scanned_observations = 0;
  // Solver iteration limit, applied per pass in the dense two-pass optimizer.
  int iterations = 0;
  bool skipped = false;
};
struct LocalBaRunStatistics {
  size_t submitted = 0, applied = 0, busy = 0, stale_rejected = 0, skipped = 0;
  LocalBaStatistics maximum;
  // Cumulative actual connectivity of submitted windows; apply feedback is
  // excluded so the same selection is counted exactly once.
  size_t maximum_historical_frames = 0;
  size_t submitted_historical_observations = 0,
         submitted_historical_shared_points = 0,
         submitted_no_historical_constraint = 0,
         submitted_candidate_scan_truncated = 0;
};
struct LocalBundleSelection {
  WindowBundleData data;
  std::vector<int> frame_ids, point_ids;
  std::vector<std::vector<size_t>> observation_indices;
  size_t active_begin = 0;
  LocalBaStatistics statistics;
  bool usable = false;
};
LocalBundleSelection SelectLocalBundle(const std::vector<StereoFrame>& frames,
                                       const std::vector<Landmark>& points,
                                       const std::vector<int>& keyframes,
                                       int window, const LocalBaBudget& budget,
                                       bool dense = false);
// Missing keep-mask entries never remove observations that did not participate.
bool MergeLocalBundle(const LocalBundleSelection& selection,
                      const WindowBundleResult& result,
                      std::vector<StereoFrame>& frames,
                      std::vector<Landmark>& points);
bool OptimizeLocalBundle(const StereoFactorFactory& factory,
                         const JointStereoOptimizer* dense_optimizer,
                         std::vector<StereoFrame>& frames,
                         std::vector<Landmark>& points,
                         const std::vector<int>& keyframes, int window,
                         int iterations, const LocalBaBudget& budget,
                         const std::function<void()>& checkpoint,
                         BundleTiming* timing, LocalBaStatistics* statistics);
}  // namespace keyframe
#endif
