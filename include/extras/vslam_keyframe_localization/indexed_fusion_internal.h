#ifndef VSLAM_EXTRAS_INDEXED_FUSION_INTERNAL_H_
#define VSLAM_EXTRAS_INDEXED_FUSION_INTERNAL_H_

#include <map>
#include <memory>
#include <vector>

#include "extras/vslam_keyframe_localization/indexed_fusion.h"

namespace keyframe {

struct IndexedFusionResult::Impl {
  MapCoordinateEpoch base_epoch;
  MapCoordinateEpoch target_epoch;
  uint64_t commit_seq = 0;
  ObservationFrameInfo target_info;
  MapFusionResult counters;
  std::vector<Observation> target;
  std::vector<IndexedFusionDecision> decisions;
  std::vector<AliasUnion> unions;
  std::vector<IndexedFusionClass> affected;
  std::shared_ptr<const AliasRevision> aliases;
};

struct IndexedObserverState {
  const FusionObservationLookup& lookup;
  uint64_t session;
  uint64_t commit_seq;
  int target_id;
  std::map<int, std::vector<int>> raw_observers;
  std::map<int, std::vector<int>> class_observers;
  std::map<int, ObservationFrameInfo> metadata;

  IndexedObserverState(const FusionObservationLookup& callbacks,
                       ObservationFrameInfo target, uint64_t through_seq);
  const std::vector<int>& NonTargetObservers(int representative,
                                             AliasBuilder& aliases);
  void MergeClasses(int keep, int retire);
  ObservationFrameInfo FrameInfo(int frame_id);
};

}  // namespace keyframe

#endif  // VSLAM_EXTRAS_INDEXED_FUSION_INTERNAL_H_
