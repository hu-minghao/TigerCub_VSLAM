#ifndef TIGER_VSLAM_STEREO_MAP_FUSION_H_
#define TIGER_VSLAM_STEREO_MAP_FUSION_H_

#include "tiger_vslam/euroc.h"

namespace keyframe {
struct MapFusionResult {
  int merged = 0;
  int added = 0;
  int conflicts = 0;
};
// Keeps stable map indices for frontend caches. Historical observations are
// rewritten to a canonical landmark; retired positions remain synchronized for
// descriptors retained by the relocalizer. No scale or pose prior is
// introduced.
class StereoMapFusion {
 public:
  MapFusionResult Apply(
      std::vector<StereoFrame>& frames, std::vector<Landmark>& points,
      int current, const std::vector<Observation>& matches,
      bool fast_path = false, bool targeted_observers = false,
      const std::vector<std::vector<int>>& archived_points = {});
  int Representative(int point) const;
  void Swap(StereoMapFusion& other) noexcept;
  void Canonicalize(StereoFrame& frame) const;
  void CanonicalizeAll(std::vector<StereoFrame>& frames,
                       size_t point_count) const;
  bool HasAliases() const;
  void Synchronize(std::vector<Landmark>& points) const;

 private:
  int Root(int point) const;
  void Resize(size_t count);
  bool ValidMatch(const Observation& match, size_t point_count) const;
  bool MayMerge(const StereoFrame& frame,
                const std::vector<Observation>& matches,
                size_t point_count) const;
  std::vector<int> parents_;
};
}  // namespace keyframe
#endif
