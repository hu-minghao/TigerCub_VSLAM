#ifndef VSLAM_EXTRAS_CANONICAL_OBSERVATIONS_H_
#define VSLAM_EXTRAS_CANONICAL_OBSERVATIONS_H_

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <vector>

#include "extras/vslam_keyframe_localization/aliases.h"
#include "extras/vslam_keyframe_localization/indexed_fusion.h"
#include "extras/vslam_keyframe_localization/observation_store.h"

namespace keyframe {

class CanonicalObservationReadView;

class CanonicalObservationRange {
 public:
  ObservationFrameInfo info() const noexcept;
  size_t size() const noexcept;
  Observation at(size_t ordinal) const;

 private:
  friend class CanonicalObservationReadView;

  CanonicalObservationRange(ObservationRange raw,
                            std::shared_ptr<const AliasRevision> aliases,
                            std::vector<size_t> ordinals);

  ObservationRange raw_;
  std::shared_ptr<const AliasRevision> aliases_;
  std::vector<size_t> ordinals_;
};

class CanonicalObservationReadView {
 public:
  CanonicalObservationReadView(ObservationReadView raw,
                               std::shared_ptr<const AliasRevision> aliases,
                               uint64_t barrier_seq);

  static CanonicalObservationReadView ForAcceptedFusion(
      ObservationReadView raw, const IndexedFusionResult& accepted);

  MapCoordinateEpoch epoch() const noexcept;
  uint64_t barrier_seq() const noexcept;
  CanonicalObservationRange Observations(int frame_id) const;
  std::vector<int> Observers(int point_id) const;
  std::optional<int> FirstKeyframeObserver(int point_id) const;

 private:
  ObservationReadView raw_;
  std::shared_ptr<const AliasRevision> aliases_;
  uint64_t barrier_seq_;
};

FusionObservationLookup MakeIndexedFusionObservationLookup(
    ObservationReadView raw);

}  // namespace keyframe

#endif  // VSLAM_EXTRAS_CANONICAL_OBSERVATIONS_H_
