#ifndef VSLAM_EXTRAS_FINAL_LOOP_DETECTION_H_
#define VSLAM_EXTRAS_FINAL_LOOP_DETECTION_H_

#include <cstddef>
#include <functional>
#include <optional>
#include <vector>

#include "extras/vslam_keyframe_localization/stereo_loop_geometry.h"
#include "extras/vslam_keyframe_localization/stereo_pose_graph.h"

namespace keyframe {

class AsyncLoopSession;
class LocalMappingBackend;

struct FinalLoopDetectionResult {
  std::vector<LoopGeometryResult> new_loops;
  size_t keyframes_queried = 0;
  size_t candidate_pairs = 0;
  size_t duplicate_pairs = 0;
  size_t geometry_checks = 0;
  size_t revisit_groups = 0;
  size_t geometry_budget_groups = 0;
  size_t unsupported_pairs = 0;
  size_t unavailable_keyframes = 0;
};

FinalLoopDetectionResult DetectFinalLoops(
    EurocReader& reader, LocalMappingBackend& owner,
    const AsyncLoopSession& online, const StereoConfig& config,
    const std::function<void()>& checkpoint = {},
    const std::function<void(int, int)>& progress = {});

namespace detail {
struct FinalLoopAppearancePair {
  int reference_node;
  int current_node;
  double score;
};

FinalLoopDetectionResult VerifyFinalLoopGroups(
    const std::vector<int>& keyframe_ids, const std::vector<CameraPose>& poses,
    const std::vector<StereoPoseGraphEdge>& online_edges,
    std::vector<FinalLoopAppearancePair> candidates,
    const std::function<std::optional<LoopGeometryResult>(int, int)>& verify,
    const std::function<void(int, int)>& progress = {});

// Shared by production detection and deterministic geometry fixtures.
// Edges index the parallel keyframe ID and pose vectors.
FinalLoopDetectionResult SelectNovelFinalLoops(
    const std::vector<int>& keyframe_ids, const std::vector<CameraPose>& poses,
    const std::vector<StereoPoseGraphEdge>& online_edges,
    std::vector<LoopGeometryResult> verified);
}  // namespace detail

}  // namespace keyframe

#endif  // VSLAM_EXTRAS_FINAL_LOOP_DETECTION_H_
