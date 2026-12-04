#ifndef TIGER_VSLAM_FINAL_LOOP_REFINEMENT_H_
#define TIGER_VSLAM_FINAL_LOOP_REFINEMENT_H_

namespace keyframe {
struct EurocPipelineFinishContext;

// Runs against the drained owner map and publishes only a validated joint
// result.
bool RefineFinalLoopMap(const EurocPipelineFinishContext& context);
}  // namespace keyframe

#endif  // TIGER_VSLAM_FINAL_LOOP_REFINEMENT_H_
