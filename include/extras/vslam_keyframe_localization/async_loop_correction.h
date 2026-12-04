#ifndef VSLAM_EXTRAS_ASYNC_LOOP_CORRECTION_H_
#define VSLAM_EXTRAS_ASYNC_LOOP_CORRECTION_H_

#include <cstdint>
#include <functional>
#include <memory>
#include <vector>

#include "extras/vslam_keyframe_localization/async_loop_types.h"

namespace keyframe {
class LocalMappingBackend;

struct AsyncLoopApplyTiming {
  double total_ms = 0.0;
  double prepare_ms = 0.0;
  double publish_ms = 0.0;
};

using AsyncLoopBeforePublish = std::function<void(
    const std::vector<StereoFrame>&, const std::vector<StereoFrame>&)>;
using AsyncLoopBeforeGeometryPublish = std::function<void(
    const std::vector<StereoFrame>&, const std::vector<CameraPose>&)>;

// Proposals and frontend poses share a fixed first-keyframe gauge. A proposal
// from another world chart is rejected without changing any live state.
bool ApplyAsyncLoopCorrection(
    const AsyncLoopProposal& proposal, uint64_t& epoch,
    std::vector<StereoFrame>& frames, std::vector<Landmark>& points,
    const std::vector<int>& keyframes, StereoMapFusion& fusion,
    Relocalizer& relocalizer, LoopEvent& event,
    AsyncLoopApplyTiming* timing = nullptr,
    std::shared_ptr<const StereoMapFusion>* committed_fusion = nullptr,
    const AsyncLoopBeforePublish& before_publish = {}, bool fast_path = false,
    bool targeted_observers = false);

bool ApplyAsyncLoopCorrection(
    const AsyncLoopProposal& proposal, uint64_t& epoch,
    LocalMappingBackend& owner, StereoMapFusion& fusion,
    Relocalizer& relocalizer, LoopEvent& event, AsyncLoopApplyTiming* timing,
    std::shared_ptr<const StereoMapFusion>* committed_fusion,
    const AsyncLoopBeforeGeometryPublish& before_publish);

LoopFusionStatus ApplyAsyncLoopFusion(
    const LoopGeometryResult& geometry, LocalMappingBackend& owner,
    StereoMapFusion& fusion,
    std::shared_ptr<const StereoMapFusion>& committed_fusion, bool fast_path,
    bool targeted_observers);

}  // namespace keyframe

#endif  // VSLAM_EXTRAS_ASYNC_LOOP_CORRECTION_H_
