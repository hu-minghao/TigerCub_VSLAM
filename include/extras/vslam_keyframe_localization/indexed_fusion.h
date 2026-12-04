#ifndef VSLAM_EXTRAS_INDEXED_FUSION_H_
#define VSLAM_EXTRAS_INDEXED_FUSION_H_

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <vector>

#include "extras/vslam_keyframe_localization/aliases.h"
#include "extras/vslam_keyframe_localization/observation_store.h"
#include "extras/vslam_keyframe_localization/stereo_map_fusion.h"

namespace keyframe {

class CanonicalObservationReadView;

struct FusionObservationLookup {
  std::function<std::vector<int>(int)> raw_observers;
  std::function<ObservationFrameInfo(int)> frame_info;
};

enum class IndexedFusionDecisionKind {
  kInvalid,
  kPresent,
  kPixelConflict,
  kObserverConflict,
  kAdded,
  kMerged,
};

struct IndexedFusionDecision {
  size_t input_ordinal = 0;
  IndexedFusionDecisionKind kind = IndexedFusionDecisionKind::kInvalid;
  Observation original_match;
  Observation effective_match;
  int keep = -1;
  int retire = -1;
  int target_ordinal = -1;
};

struct IndexedFusionClass {
  int representative = -1;
  std::vector<int> observer_frames;
  std::optional<int> first_keyframe;
};

class IndexedFusionResult {
 public:
  ~IndexedFusionResult();
  IndexedFusionResult(const IndexedFusionResult&) = delete;
  IndexedFusionResult& operator=(const IndexedFusionResult&) = delete;
  IndexedFusionResult(IndexedFusionResult&&) = delete;
  IndexedFusionResult& operator=(IndexedFusionResult&&) = delete;

  MapCoordinateEpoch base_epoch() const noexcept;
  MapCoordinateEpoch target_epoch() const noexcept;
  uint64_t commit_seq() const noexcept;
  ObservationFrameInfo target_info() const noexcept;
  MapFusionResult counters() const noexcept;
  size_t target_size() const noexcept;
  Observation TargetAt(size_t ordinal) const;
  size_t decision_count() const noexcept;
  IndexedFusionDecision DecisionAt(size_t ordinal) const;
  std::vector<AliasUnion> AcceptedUnions() const;
  size_t affected_class_count() const noexcept;
  IndexedFusionClass AffectedClassAt(size_t ordinal) const;
  int Canonical(int point) const;
  std::vector<int> Members(int point) const;

 private:
  struct Impl;
  explicit IndexedFusionResult(std::unique_ptr<Impl> impl);
  std::unique_ptr<Impl> impl_;
  friend std::unique_ptr<const IndexedFusionResult> PrepareIndexedFusion(
      std::shared_ptr<const AliasRevision>, uint64_t, ObservationFrameInfo,
      const std::vector<Observation>&, size_t, const std::vector<Observation>&,
      const FusionObservationLookup&);
  friend std::shared_ptr<const AliasRevision> MaterializeIndexedFusionAliases(
      const IndexedFusionResult&);
  friend class CanonicalObservationReadView;
};

std::unique_ptr<const IndexedFusionResult> PrepareIndexedFusion(
    std::shared_ptr<const AliasRevision> base, uint64_t commit_seq,
    ObservationFrameInfo target_info,
    const std::vector<Observation>& target_observations, size_t point_count,
    const std::vector<Observation>& original_matches,
    const FusionObservationLookup& lookup);

std::shared_ptr<const AliasRevision> MaterializeIndexedFusionAliases(
    const IndexedFusionResult& result);

}  // namespace keyframe

#endif  // VSLAM_EXTRAS_INDEXED_FUSION_H_
