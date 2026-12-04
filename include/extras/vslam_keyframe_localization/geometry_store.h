#ifndef VSLAM_EXTRAS_GEOMETRY_STORE_H_
#define VSLAM_EXTRAS_GEOMETRY_STORE_H_

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <vector>

#include "extras/vslam_keyframe_localization/geometry_records.h"

namespace keyframe {
class FrozenGeometrySource;
class GeometryReadOperation;
class PendingGeometryReadView;
class PreparedGeometrySource;
class PreparedMapWrite;
class MapWriteTestPeer;

class GeometrySnapshot {
 public:
  ~GeometrySnapshot();
  GeometrySnapshot(const GeometrySnapshot&) = delete;
  GeometrySnapshot& operator=(const GeometrySnapshot&) = delete;
  GeometrySnapshot(GeometrySnapshot&&) = delete;
  GeometrySnapshot& operator=(GeometrySnapshot&&) = delete;

  MapCoordinateEpoch epoch() const noexcept;
  uint64_t watermark() const noexcept;
  size_t point_count() const noexcept;
  size_t frame_count() const noexcept;
  std::vector<int> PointIdsForArchive() const;
  std::vector<int> FrameIdsForArchive() const;

 private:
  struct Impl;
  explicit GeometrySnapshot(std::shared_ptr<const Impl> impl);
  std::shared_ptr<const Impl> impl_;

  friend class GeometryArchiveBuilder;
  friend class GeometryReadOperation;
  friend class PreparedGeometrySource;
  friend class FrozenGeometrySource;
  friend class PendingGeometryReadView;
};

class GeometryArchiveBuilder {
 public:
  explicit GeometryArchiveBuilder(MapCoordinateEpoch epoch);
  ~GeometryArchiveBuilder();
  GeometryArchiveBuilder(const GeometryArchiveBuilder&) = delete;
  GeometryArchiveBuilder& operator=(const GeometryArchiveBuilder&) = delete;
  GeometryArchiveBuilder(GeometryArchiveBuilder&&) = delete;
  GeometryArchiveBuilder& operator=(GeometryArchiveBuilder&&) = delete;

  void PutPoint(GeometryPointRecord record);
  void PutFrame(GeometryFrameRecord record);
  std::shared_ptr<const GeometrySnapshot> Freeze(uint64_t watermark) const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

class GeometryOverlay {
 public:
  explicit GeometryOverlay(MapCoordinateEpoch epoch);
  ~GeometryOverlay();
  GeometryOverlay(const GeometryOverlay&) = delete;
  GeometryOverlay& operator=(const GeometryOverlay&) = delete;
  GeometryOverlay(GeometryOverlay&&) = delete;
  GeometryOverlay& operator=(GeometryOverlay&&) = delete;

  void PutPoint(GeometryPointRecord record);
  void PutFrame(GeometryFrameRecord record);
  MapCoordinateEpoch epoch() const noexcept;
  uint64_t generation() const noexcept;
  size_t retained_point_count() const noexcept;
  size_t retained_frame_count() const noexcept;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;

  friend class PreparedMapWrite;
  friend class MapWriteTestPeer;
  friend class GeometryReadOperation;
  friend class PreparedGeometrySource;
  friend class FrozenGeometrySource;
  friend class PendingGeometryReadView;
};

class FrozenGeometrySource {
 public:
  ~FrozenGeometrySource();
  FrozenGeometrySource(const FrozenGeometrySource&) = delete;
  FrozenGeometrySource& operator=(const FrozenGeometrySource&) = delete;
  FrozenGeometrySource(FrozenGeometrySource&&) = delete;
  FrozenGeometrySource& operator=(FrozenGeometrySource&&) = delete;

  MapCoordinateEpoch epoch() const noexcept;
  uint64_t watermark() const noexcept;
  std::vector<int> PointIdsForArchive() const;
  std::vector<int> FrameIdsForArchive() const;

 private:
  struct Impl;
  FrozenGeometrySource(std::shared_ptr<const GeometrySnapshot> root,
                       uint64_t watermark);
  std::unique_ptr<Impl> impl_;

  friend class GeometryReadOperation;
  friend class PreparedGeometrySource;
};

class GeometryReadOperation {
 public:
  // A borrowed overlay must outlive this operation, and borrowed operations
  // must finish before the overlay is sealed.
  explicit GeometryReadOperation(std::shared_ptr<const GeometrySnapshot> root,
                                 const GeometryOverlay* overlay = nullptr);
  explicit GeometryReadOperation(
      std::shared_ptr<const FrozenGeometrySource> source);

  MapCoordinateEpoch epoch() const;
  GeometryPointRecord PointRecord(int raw_point_id) const;
  GeometryFrameRecord FrameRecord(int frame_id) const;
  std::optional<GeometryPointRecord> FindPointRecord(int raw_point_id) const;
  std::optional<GeometryFrameRecord> FindFrameRecord(int frame_id) const;

 private:
  std::shared_ptr<const GeometrySnapshot> root_;
  const GeometryOverlay* overlay_ = nullptr;
  std::shared_ptr<const FrozenGeometrySource> source_;
  uint64_t generation_ = 0;
  bool owned_source_ = false;
  void CheckUsable() const;

  friend class PreparedGeometrySource;
  friend class PendingGeometryReadView;
};

class PreparedGeometrySource {
 public:
  // The referenced overlay must outlive token use. Complete borrowed previews
  // before Seal transfers the caller's unique owner.
  PreparedGeometrySource(std::shared_ptr<const GeometrySnapshot> root,
                         GeometryOverlay& overlay, uint64_t through_seq);
  ~PreparedGeometrySource();
  PreparedGeometrySource(const PreparedGeometrySource&) = delete;
  PreparedGeometrySource& operator=(const PreparedGeometrySource&) = delete;
  PreparedGeometrySource(PreparedGeometrySource&&) = delete;
  PreparedGeometrySource& operator=(PreparedGeometrySource&&) = delete;

  GeometryReadOperation Preview() const;
  std::shared_ptr<const FrozenGeometrySource> Seal(
      std::unique_ptr<GeometryOverlay>& overlay);

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace keyframe

#endif  // VSLAM_EXTRAS_GEOMETRY_STORE_H_
