#ifndef VSLAM_EXTRAS_TAIL_ANCHOR_INDEX_H_
#define VSLAM_EXTRAS_TAIL_ANCHOR_INDEX_H_

#include <cstddef>
#include <memory>
#include <optional>
#include <unordered_map>
#include <vector>

#include "extras/vslam_keyframe_localization/map_coordinates.h"

namespace keyframe {
struct TailAnchorLookup {
  int prepared_ancestor_id = -1;
  GraphCoordinateBasis tail_basis_at_birth;
  size_t jump_table_probes = 0;
};

class TailAnchorIndex {
 public:
  TailAnchorIndex();
  ~TailAnchorIndex();

  TailAnchorIndex(const TailAnchorIndex&) = delete;
  TailAnchorIndex& operator=(const TailAnchorIndex&) = delete;
  TailAnchorIndex(TailAnchorIndex&&) = delete;
  TailAnchorIndex& operator=(TailAnchorIndex&&) = delete;

  void AddRoot(const GraphCoordinateBasis& root);
  GraphCoordinateBasis Append(int frame_id,
                              const GraphCoordinateBasis& current_parent_basis,
                              const CameraPose& parent_from_child);
  std::optional<TailAnchorLookup> LookupTail(
      int frame_id, int prepared_through_frame_id,
      MapCoordinateEpoch base_epoch) const;
  size_t size() const noexcept;

 private:
  struct Node;

  std::vector<std::unique_ptr<Node>> nodes_;
  std::unordered_map<int, size_t> id_to_slot_;
};
}  // namespace keyframe

#endif  // VSLAM_EXTRAS_TAIL_ANCHOR_INDEX_H_
