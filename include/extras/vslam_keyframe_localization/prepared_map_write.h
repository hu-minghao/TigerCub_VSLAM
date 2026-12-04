#ifndef VSLAM_EXTRAS_PREPARED_MAP_WRITE_H_
#define VSLAM_EXTRAS_PREPARED_MAP_WRITE_H_

#include "extras/vslam_keyframe_localization/geometry_store.h"
#include "extras/vslam_keyframe_localization/observation_store.h"

namespace keyframe {
class LocalMapWriteJournal;
class PreparedMapWrite;
struct LocalMapWriteBatch {
  uint64_t sequence = 0;
  std::vector<GeometryPointRecord> points;
  std::vector<GeometryFrameRecord> frames;
  std::vector<FrozenObservationFrame> observation_frames;
};

// Exact displaced/current allocations, not a backend retirement service. Before
// dropping the last frontend protection, callers must transfer this lease to a
// retained backend ticket and keep it until independent old ranges release.
class LocalMapWriteLease {
 public:
  ~LocalMapWriteLease();
  LocalMapWriteLease(const LocalMapWriteLease&) = delete;
  LocalMapWriteLease& operator=(const LocalMapWriteLease&) = delete;
  LocalMapWriteLease(LocalMapWriteLease&&) = delete;
  LocalMapWriteLease& operator=(LocalMapWriteLease&&) = delete;
  uint64_t sequence() const noexcept;
  MapCoordinateEpoch epoch() const noexcept;
  size_t point_write_count() const noexcept;
  size_t frame_write_count() const noexcept;
  size_t observation_write_count() const noexcept;

 private:
  struct Impl;
  LocalMapWriteLease();
  std::unique_ptr<Impl> impl_;
  friend class PreparedMapWrite;
  friend class LocalMapWriteJournal;
  friend class MapWriteTestPeer;
};

// Both borrowed overlays must outlive all token operations. All live borrowed
// reads/writes, including preparation and installation, use geometry's owner
// thread without interleaving. Independent immutable ranges may cross threads.
// Root completeness and cross-transaction global sequence order are facade
// preconditions. Preparation may consume the batch before a noncommitted error.
class PreparedMapWrite {
 public:
  PreparedMapWrite(GeometryOverlay& geometry, ObservationOverlay& observations,
                   LocalMapWriteBatch batch);
  ~PreparedMapWrite();
  PreparedMapWrite(const PreparedMapWrite&) = delete;
  PreparedMapWrite& operator=(const PreparedMapWrite&) = delete;
  PreparedMapWrite(PreparedMapWrite&&) = delete;
  PreparedMapWrite& operator=(PreparedMapWrite&&) = delete;
  void Validate() const;
  std::shared_ptr<const LocalMapWriteLease> Commit();

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
  void StageGeometry(LocalMapWriteBatch& batch);
  void StageObservations(LocalMapWriteBatch& batch);
  void CheckRoles() const;
  void InstallGeometry() noexcept;
  void InstallObservations() noexcept;
  friend class LocalMapWriteJournal;
  friend class MapWriteTestPeer;
};
}  // namespace keyframe
#endif  // VSLAM_EXTRAS_PREPARED_MAP_WRITE_H_
