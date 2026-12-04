#ifndef VSLAM_EXTRAS_GEOMETRY_PENDING_VIEW_H_
#define VSLAM_EXTRAS_GEOMETRY_PENDING_VIEW_H_

#include "extras/vslam_keyframe_localization/geometry_store.h"

namespace keyframe {
// Borrowed overlays must remain alive on their owner thread for this view.
// Source completeness and adoption of a complete intermediate root are caller
// preconditions; matching epochs alone cannot establish completeness.
class PendingGeometryReadView {
 public:
  PendingGeometryReadView(GeometryReadOperation source,
                          std::shared_ptr<const GeometryCorrection> correction,
                          const GeometryOverlay* current = nullptr);
  MapCoordinateEpoch target_epoch() const noexcept;
  GeometryPointValue Point(int raw_point_id) const;
  GeometryFrameValue Frame(int frame_id) const;
  GeometryPointRecord MaterializePoint(
      int raw_point_id, std::optional<GraphCoordinateBasis> target_basis) const;
  GeometryFrameRecord MaterializeFrame(int frame_id,
                                       GraphCoordinateBasis target_basis) const;

 private:
  GeometryReadOperation source_;
  std::shared_ptr<const GeometryCorrection> correction_;
  const GeometryOverlay* current_;
  uint64_t current_generation_ = 0;
  void CheckUsable() const;
  GeometryPointRecord SelectPoint(int id) const;
  GeometryFrameRecord SelectFrame(int id) const;
  CameraPose SourceHost(int id) const;
  CameraPose CurrentHost(int id) const;
};
}  // namespace keyframe
#endif  // VSLAM_EXTRAS_GEOMETRY_PENDING_VIEW_H_
