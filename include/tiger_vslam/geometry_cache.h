#ifndef TIGER_VSLAM_GEOMETRY_CACHE_H_
#define TIGER_VSLAM_GEOMETRY_CACHE_H_

#include <cstdint>

#include "tiger_vslam/geometry_correction.h"
#include "tiger_vslam/map_coordinates.h"

namespace keyframe {
struct GeometryPointCache {
  int point_id = -1;
  uint64_t last_seq = 0;
  uint64_t revision = 0;
  MapPointCoordinates coordinates;
  CameraPose source_host_pose;
};

struct GeometryFrameCache {
  int frame_id = -1;
  uint64_t last_seq = 0;
  uint64_t revision = 0;
  bool keyframe = false;
  MapPoseCoordinates coordinates;
  FrozenAnchorRelation frozen_from_anchor;
  CameraPose source_anchor_pose;
};

struct GeometryPointValue {
  Vector3 world = Vector3::Zero();
  int anchor_id = -1;
  CameraPose live_anchor_pose;
  MapCoordinateEpoch epoch;
};

struct GeometryFrameValue {
  CameraPose world;
  CameraPose from_anchor;
  int anchor_id = -1;
  CameraPose live_anchor_pose;
  MapCoordinateEpoch epoch;
};

GeometryPointValue ReadLegacyGeometryPoint(
    const GeometryPointCache& cache, MapCoordinateEpoch target_epoch,
    const GeometryCorrection* correction = nullptr);
GeometryFrameValue ReadLegacyGeometryFrame(
    const GeometryFrameCache& cache, MapCoordinateEpoch target_epoch,
    const GeometryCorrection* correction = nullptr);
}  // namespace keyframe

#endif  // TIGER_VSLAM_GEOMETRY_CACHE_H_
