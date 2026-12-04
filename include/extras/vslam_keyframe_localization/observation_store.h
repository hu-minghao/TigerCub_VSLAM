#ifndef VSLAM_EXTRAS_OBSERVATION_STORE_H_
#define VSLAM_EXTRAS_OBSERVATION_STORE_H_

#include <cstddef>
#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <vector>

#include "extras/vslam_keyframe_localization/euroc.h"

namespace keyframe {

struct ObservationFrameInfo {
  uint64_t session = 0;
  int frame_id = -1;
  bool keyframe = false;
  uint64_t last_seq = 0;
  uint64_t revision = 0;
};

class ObservationArchiveBuilder;
class ObservationOverlay;
class ObservationReadView;
class CanonicalObservationReadView;
class PreparedMapWrite;
class PreparedObservationWrite;
struct ObservationWriteState;
class MapWriteTestPeer;

class FrozenObservationFrame {
 public:
  FrozenObservationFrame(ObservationFrameInfo info,
                         std::vector<Observation> observations);

  ObservationFrameInfo info() const noexcept;
  // Sorted distinct raw point IDs of this frame.
  const std::vector<int>& point_ids() const noexcept { return point_ids_; }

 private:
  friend class PreparedMapWrite;
  friend struct ObservationWriteState;
  friend class ObservationArchiveBuilder;
  friend class ObservationOverlay;
  friend class ObservationReadView;
  friend class ObservationRange;

  ObservationFrameInfo info_;
  std::vector<Observation> observations_;
  std::vector<int> point_ids_;
};

class ObservationSnapshot {
 public:
  ObservationSnapshot(const ObservationSnapshot&) = delete;
  ObservationSnapshot& operator=(const ObservationSnapshot&) = delete;
  ObservationSnapshot(ObservationSnapshot&&) = delete;
  ObservationSnapshot& operator=(ObservationSnapshot&&) = delete;

  uint64_t session() const noexcept;
  uint64_t watermark() const noexcept;
  size_t frame_count() const noexcept;

 private:
  friend class ObservationArchiveBuilder;
  friend class ObservationReadView;
  friend class ObservationRange;

  ObservationSnapshot(uint64_t session, uint64_t watermark);

  uint64_t session_;
  uint64_t watermark_;
  std::map<int, std::shared_ptr<const FrozenObservationFrame>> frames_;
  std::map<int, std::vector<int>> postings_;
};

class ObservationArchiveBuilder {
 public:
  explicit ObservationArchiveBuilder(uint64_t session);
  ~ObservationArchiveBuilder();
  ObservationArchiveBuilder(const ObservationArchiveBuilder&) = delete;
  ObservationArchiveBuilder& operator=(const ObservationArchiveBuilder&) =
      delete;

  void PutFrame(FrozenObservationFrame frame);
  std::shared_ptr<const ObservationSnapshot> Freeze(uint64_t watermark) const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

class ObservationOverlay {
 public:
  explicit ObservationOverlay(uint64_t session);
  ~ObservationOverlay();
  ObservationOverlay(const ObservationOverlay&) = delete;
  ObservationOverlay& operator=(const ObservationOverlay&) = delete;

  void PutFrame(FrozenObservationFrame frame);
  uint64_t session() const noexcept;
  uint64_t generation() const noexcept;
  size_t retained_frame_count() const noexcept;
  size_t posting_entry_count() const noexcept;

 private:
  friend class PreparedMapWrite;
  friend class PreparedObservationWrite;
  friend struct ObservationWriteState;
  friend class MapWriteTestPeer;
  friend class ObservationReadView;

  struct Impl;
  std::unique_ptr<Impl> impl_;
};

// The borrowed overlay must outlive the token. Preparation, validation and
// installation run on the preparing thread without interleaved writes. Prepare
// consumes only affected frames; Commit validates then installs without
// allocation.
class PreparedObservationWrite {
 public:
  PreparedObservationWrite(ObservationOverlay& overlay,
                           std::vector<FrozenObservationFrame> frames);
  ~PreparedObservationWrite();
  PreparedObservationWrite(const PreparedObservationWrite&) = delete;
  PreparedObservationWrite& operator=(const PreparedObservationWrite&) = delete;
  PreparedObservationWrite(PreparedObservationWrite&&) = delete;
  PreparedObservationWrite& operator=(PreparedObservationWrite&&) = delete;

  void Validate() const;
  void Commit();

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

class ObservationRange {
 public:
  ObservationFrameInfo info() const noexcept;
  size_t size() const noexcept;
  Observation at(size_t ordinal) const;
  const std::vector<int>& point_ids() const noexcept {
    return record_->point_ids();
  }

 private:
  friend class ObservationReadView;

  ObservationRange(std::shared_ptr<const ObservationSnapshot> root,
                   std::shared_ptr<const FrozenObservationFrame> record);

  std::shared_ptr<const ObservationSnapshot> root_;
  std::shared_ptr<const FrozenObservationFrame> record_;
};

class ObservationReadView {
 public:
  explicit ObservationReadView(std::shared_ptr<const ObservationSnapshot> root,
                               const ObservationOverlay* overlay = nullptr);

  ObservationRange RawObservations(int frame_id) const;
  std::vector<int> RawObservers(int point_id) const;
  // Returns no value when checking the complete posting would exceed the cap.
  std::optional<std::vector<int>> BoundedRawObservers(
      int point_id, size_t max_candidates) const;
  std::optional<int> FirstRawKeyframeObserver(int point_id) const;
  uint64_t session() const;

 private:
  friend class ObservationRange;

  void CheckGeneration() const;
  std::shared_ptr<const FrozenObservationFrame> EffectiveFrame(
      int frame_id) const;

  std::shared_ptr<const ObservationSnapshot> root_;
  const ObservationOverlay* overlay_;
  uint64_t overlay_generation_;
};

}  // namespace keyframe

#endif  // VSLAM_EXTRAS_OBSERVATION_STORE_H_
