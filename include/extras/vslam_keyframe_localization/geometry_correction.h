#ifndef VSLAM_EXTRAS_GEOMETRY_CORRECTION_H_
#define VSLAM_EXTRAS_GEOMETRY_CORRECTION_H_

#include <map>
#include <vector>

#include "extras/vslam_keyframe_localization/map_coordinates.h"

namespace keyframe {
class GeometryCorrection {
 public:
  GeometryCorrection(MapCoordinateEpoch base_epoch, std::vector<int> solved_ids,
                     std::vector<CameraPose> before,
                     std::vector<CameraPose> after);
  ~GeometryCorrection() = default;
  GeometryCorrection(const GeometryCorrection&) = delete;
  GeometryCorrection& operator=(const GeometryCorrection&) = delete;
  GeometryCorrection(GeometryCorrection&&) = delete;
  GeometryCorrection& operator=(GeometryCorrection&&) = delete;

  MapCoordinateEpoch base_epoch() const noexcept { return base_epoch_; }
  MapCoordinateEpoch target_epoch() const noexcept { return target_epoch_; }
  CameraPose CorrectLiveAnchor(int anchor_id, const CameraPose& live) const;

 private:
  MapCoordinateEpoch base_epoch_;
  MapCoordinateEpoch target_epoch_;
  std::vector<int> solved_ids_;
  std::map<int, CameraPose> solved_deltas_;
  CameraPose direct_tail_delta_;
};
}  // namespace keyframe

#endif  // VSLAM_EXTRAS_GEOMETRY_CORRECTION_H_
