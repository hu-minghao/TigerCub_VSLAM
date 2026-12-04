#ifndef VSLAM_KEYFRAME_TRACKING_BUDGET_H_
#define VSLAM_KEYFRAME_TRACKING_BUDGET_H_

namespace keyframe {
struct TrackingBudget {
  int max_frames = 64;
  int max_points = 6000;
  int max_observations = 2000;
  int max_local_candidates = 1200;
  int max_local_additions = 200;
  int max_recovery_entries = 20;
  int pose_iterations = 10;
  int pose_refine_iterations = 5;
  double soft_time_ms = 0;
};
enum class LocalBaNeighborhood { kLegacy, kTemporal, kCovisibility };
struct LocalBaBudget {
  int fixed_frames = 8;
  int max_points = 6000;
  int max_observations = 24000;
  LocalBaNeighborhood neighborhood = LocalBaNeighborhood::kLegacy;
};
}  // namespace keyframe
#endif
