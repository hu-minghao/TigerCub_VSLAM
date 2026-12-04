#ifndef VSLAM_EXTRAS_LOOP_EVENT_H_
#define VSLAM_EXTRAS_LOOP_EVENT_H_

#include <string>
#include <vector>

#include "extras/vslam_keyframe_localization/loop_constraint.h"

namespace keyframe {

enum class LoopFusionStatus {
  kNotRequested,
  kUnchanged,
  kCommitted,
  kFailed,
  kDeferred
};

struct LoopEvent {
  int reference = -1;
  int current = -1;
  std::string stage;
  std::string reason;
  double score = 0.0;
  int matches = 0;
  int inliers = 0;
  bool accepted = false;
  std::vector<LoopMatchPixel> match_pixels;
  double correction_m = 0.0;
  double correction_rad = 0.0;
  double initial_cost = 0.0;
  double final_cost = 0.0;
  int iterations = 0;
  int iteration_limit = 0;
  LoopConstraint constraint;
  LoopFusionStatus fusion_status = LoopFusionStatus::kNotRequested;
  int online_effect_frame = -1;
  double enqueue_to_apply_ms = -1;
  double proposal_to_apply_ms = -1;
  double enqueue_to_ready_ms = -1;
};

}  // namespace keyframe

#endif  // VSLAM_EXTRAS_LOOP_EVENT_H_
