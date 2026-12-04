#ifndef VSLAM_EXTRAS_GEOMETRY_STORE_INTERNAL_H_
#define VSLAM_EXTRAS_GEOMETRY_STORE_INTERNAL_H_

#include <map>
#include <thread>
#include <unordered_map>

#include "extras/vslam_keyframe_localization/geometry_store.h"

namespace keyframe {
struct GeometrySnapshot::Impl {
  MapCoordinateEpoch epoch;
  uint64_t watermark = 0;
  std::unordered_map<int, std::shared_ptr<const GeometryPointRecord>> points;
  std::unordered_map<int, std::shared_ptr<const GeometryFrameRecord>> frames;
};

struct GeometryArchiveBuilder::Impl {
  explicit Impl(MapCoordinateEpoch value) : epoch(value) {}
  MapCoordinateEpoch epoch;
  uint64_t max_seq = 0;
  std::unordered_map<int, std::shared_ptr<const GeometryPointRecord>> points;
  std::unordered_map<int, std::shared_ptr<const GeometryFrameRecord>> frames;
};

struct GeometryOverlay::Impl {
  explicit Impl(MapCoordinateEpoch value)
      : epoch(value), owner_thread(std::this_thread::get_id()) {}
  MapCoordinateEpoch epoch;
  uint64_t generation = 0;
  uint64_t max_seq = 0;
  bool sealed = false;
  std::thread::id owner_thread;
  std::map<int, std::shared_ptr<const GeometryPointRecord>> points;
  std::map<int, std::shared_ptr<const GeometryFrameRecord>> frames;
};

struct FrozenGeometrySource::Impl {
  Impl(std::shared_ptr<const GeometrySnapshot> value, uint64_t mark)
      : root(std::move(value)), watermark(mark) {}
  std::shared_ptr<const GeometrySnapshot> root;
  uint64_t watermark = 0;
  std::unique_ptr<GeometryOverlay> overlay;
};

struct PreparedGeometrySource::Impl {
  std::shared_ptr<const GeometrySnapshot> root;
  GeometryOverlay* overlay = nullptr;
  uint64_t generation = 0;
  std::shared_ptr<FrozenGeometrySource> destination;
  bool closed = false;
};
}  // namespace keyframe

#endif  // VSLAM_EXTRAS_GEOMETRY_STORE_INTERNAL_H_
