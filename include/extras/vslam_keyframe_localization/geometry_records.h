#ifndef VSLAM_EXTRAS_GEOMETRY_RECORDS_H_
#define VSLAM_EXTRAS_GEOMETRY_RECORDS_H_

#include <optional>

#include "extras/vslam_keyframe_localization/geometry_cache.h"

namespace keyframe {
class GeometryArchiveBuilder;
class GeometryOverlay;
class GeometryReadOperation;
class PendingGeometryReadView;

class GeometryPointRecord {
 public:
  GeometryPointRecord(GeometryPointCache cache,
                      std::optional<GraphCoordinateBasis> basis_at_capture);
  GeometryPointRecord(const GeometryPointRecord&) = default;
  GeometryPointRecord& operator=(const GeometryPointRecord&) = default;
  GeometryPointRecord(GeometryPointRecord&&) noexcept = default;
  GeometryPointRecord& operator=(GeometryPointRecord&&) noexcept = default;

  int id() const noexcept;
  uint64_t last_seq() const noexcept;
  uint64_t revision() const noexcept;
  MapCoordinateEpoch epoch() const noexcept;
  MapPointCoordinates coordinates() const;
  std::optional<GraphCoordinateBasis> basis_at_capture() const;
  CameraPose source_host_pose_at_capture() const;

 private:
  GeometryPointCache cache_;
  std::optional<GraphCoordinateBasis> basis_at_capture_;

  friend class GeometryArchiveBuilder;
  friend class GeometryOverlay;
  friend class GeometryReadOperation;
  friend class PendingGeometryReadView;
};

class GeometryFrameRecord {
 public:
  GeometryFrameRecord(GeometryFrameCache cache,
                      GraphCoordinateBasis basis_at_capture);
  GeometryFrameRecord(const GeometryFrameRecord&) = default;
  GeometryFrameRecord& operator=(const GeometryFrameRecord&) = default;
  GeometryFrameRecord(GeometryFrameRecord&&) noexcept = default;
  GeometryFrameRecord& operator=(GeometryFrameRecord&&) noexcept = default;

  int id() const noexcept;
  uint64_t last_seq() const noexcept;
  uint64_t revision() const noexcept;
  MapCoordinateEpoch epoch() const noexcept;
  bool keyframe() const noexcept;
  MapPoseCoordinates coordinates() const;
  GraphCoordinateBasis basis_at_capture() const;
  FrozenAnchorRelation frozen_from_anchor() const;
  CameraPose source_anchor_pose_at_capture() const;

 private:
  GeometryFrameCache cache_;
  GraphCoordinateBasis basis_at_capture_;

  friend class GeometryArchiveBuilder;
  friend class GeometryOverlay;
  friend class GeometryReadOperation;
  friend class PendingGeometryReadView;
};
}  // namespace keyframe

#endif  // VSLAM_EXTRAS_GEOMETRY_RECORDS_H_
