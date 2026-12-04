#ifndef VSLAM_EXTRAS_MAP_COORDINATES_H_
#define VSLAM_EXTRAS_MAP_COORDINATES_H_

#include <cstdint>

#include "extras/vslam_keyframe_localization/euroc.h"

namespace keyframe {
struct MapCoordinateEpoch {
  uint64_t session = 0;
  uint64_t global_epoch = 0;
};

struct GraphCoordinateBasis {
  int anchor_id = -1;
  MapCoordinateEpoch epoch;
  CameraPose graph_pose;
};

struct MapPoseCoordinates {
  int anchor_id = -1;
  MapCoordinateEpoch cache_epoch;
  CameraPose relative;
  CameraPose world_cache;
};

struct MapPointCoordinates {
  int anchor_id = -1;
  MapCoordinateEpoch cache_epoch;
  Vector3 graph_position = Vector3::Zero();
  Vector3 world_cache = Vector3::Zero();
};

struct FrozenAnchorRelation {
  MapCoordinateEpoch epoch;
  CameraPose from_anchor;
};

MapPoseCoordinates CaptureMapPose(const CameraPose& world,
                                  const GraphCoordinateBasis& basis);
CameraPose ResolveMapPose(const MapPoseCoordinates& value,
                          const GraphCoordinateBasis& basis);
MapPointCoordinates CaptureMapPoint(const Vector3& world,
                                    const GraphCoordinateBasis& basis);
MapPointCoordinates CaptureUnhostedMapPoint(const Vector3& world,
                                            MapCoordinateEpoch epoch);
Vector3 ResolveMapPoint(const MapPointCoordinates& value,
                        const GraphCoordinateBasis& basis);
MapPointCoordinates RehostMapPoint(const MapPointCoordinates& value,
                                   const GraphCoordinateBasis& previous_basis,
                                   const GraphCoordinateBasis& next_basis);
FrozenAnchorRelation CaptureFrozenAnchorRelation(
    const CameraPose& ordinary_world, const CameraPose& live_anchor_world,
    MapCoordinateEpoch epoch);
}  // namespace keyframe

#endif  // VSLAM_EXTRAS_MAP_COORDINATES_H_
