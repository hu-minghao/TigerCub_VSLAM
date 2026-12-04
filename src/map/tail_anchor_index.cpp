#include "extras/vslam_keyframe_localization/tail_anchor_index.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace keyframe {
namespace {
constexpr size_t kNoSlot = std::numeric_limits<size_t>::max();

bool IsValidPose(const CameraPose& pose) {
  return pose.translation.allFinite() && pose.rotation.allFinite() &&
         (pose.rotation.transpose() * pose.rotation - Matrix3::Identity())
                 .norm() <= 1e-6 &&
         std::abs(pose.rotation.determinant() - 1) <= 1e-6;
}

void ValidateEpoch(const MapCoordinateEpoch& epoch) {
  if (epoch.session == 0)
    throw std::invalid_argument("Tail anchor session must be nonzero");
}

void ValidateBasis(const GraphCoordinateBasis& basis) {
  if (basis.anchor_id < 0)
    throw std::invalid_argument("Tail anchor ID must be nonnegative");
  ValidateEpoch(basis.epoch);
  if (!IsValidPose(basis.graph_pose))
    throw std::invalid_argument("Invalid tail anchor graph pose");
}

void ValidateEdge(const CameraPose& edge) {
  if (!IsValidPose(edge))
    throw std::invalid_argument("Invalid parent-from-child pose");
}
}  // namespace

struct TailAnchorIndex::Node {
  struct Jump {
    size_t ancestor_slot;
    uint64_t minimum_birth_epoch;
  };

  GraphCoordinateBasis basis;
  size_t parent_slot = kNoSlot;
  std::vector<Jump> jumps;
};

TailAnchorIndex::TailAnchorIndex() = default;
TailAnchorIndex::~TailAnchorIndex() = default;

void TailAnchorIndex::AddRoot(const GraphCoordinateBasis& root) {
  if (!nodes_.empty())
    throw std::invalid_argument("Tail anchor root was already added");
  ValidateBasis(root);

  auto node = std::make_unique<Node>();
  node->basis = root;
  nodes_.reserve(1);
  id_to_slot_.reserve(1);
  const auto inserted = id_to_slot_.emplace(root.anchor_id, 0);
  if (!inserted.second) throw std::invalid_argument("Duplicate tail anchor ID");
  nodes_.push_back(std::move(node));
}

GraphCoordinateBasis TailAnchorIndex::Append(
    int frame_id, const GraphCoordinateBasis& current_parent_basis,
    const CameraPose& parent_from_child) {
  if (nodes_.empty())
    throw std::invalid_argument("Cannot append to an empty tail anchor index");
  if (frame_id < 0 || frame_id <= nodes_.back()->basis.anchor_id)
    throw std::invalid_argument("Tail anchor IDs must strictly increase");
  ValidateBasis(current_parent_basis);
  ValidateEdge(parent_from_child);

  const auto parent_it = id_to_slot_.find(current_parent_basis.anchor_id);
  if (parent_it == id_to_slot_.end())
    throw std::invalid_argument("Tail anchor parent ID is unknown");
  const size_t parent_slot = parent_it->second;
  const Node& parent = *nodes_[parent_slot];
  if (current_parent_basis.epoch.session !=
          nodes_.front()->basis.epoch.session ||
      current_parent_basis.epoch.session != parent.basis.epoch.session)
    throw std::invalid_argument("Tail anchor sessions do not match");
  if (current_parent_basis.epoch.global_epoch < parent.basis.epoch.global_epoch)
    throw std::invalid_argument("Current parent basis predates its birth");
  if (current_parent_basis.epoch.global_epoch <
      nodes_.back()->basis.epoch.global_epoch)
    throw std::invalid_argument("Tail anchor birth epochs must not decrease");

  GraphCoordinateBasis child;
  child.anchor_id = frame_id;
  child.epoch = current_parent_basis.epoch;
  child.graph_pose =
      Compose(Inverse(parent_from_child), current_parent_basis.graph_pose);
  if (!IsValidPose(child.graph_pose))
    throw std::invalid_argument("Derived tail anchor graph pose is invalid");

  auto node = std::make_unique<Node>();
  node->basis = child;
  node->parent_slot = parent_slot;
  node->jumps.push_back({parent_slot, child.epoch.global_epoch});
  for (size_t level = 1;; ++level) {
    const size_t midpoint_slot = node->jumps[level - 1].ancestor_slot;
    const Node& midpoint = *nodes_[midpoint_slot];
    if (midpoint.jumps.size() < level) break;
    const Node::Jump& upper_half = midpoint.jumps[level - 1];
    node->jumps.push_back({upper_half.ancestor_slot,
                           std::min(node->jumps[level - 1].minimum_birth_epoch,
                                    upper_half.minimum_birth_epoch)});
  }

  const size_t child_slot = nodes_.size();
  if (child_slot == nodes_.max_size())
    throw std::length_error("Tail anchor index reached maximum size");
  if (child_slot == nodes_.capacity()) {
    const size_t capacity = nodes_.capacity();
    const size_t max_capacity = nodes_.max_size();
    size_t next_capacity = 1;
    if (capacity > 0) {
      next_capacity = capacity > max_capacity / 2 ? max_capacity : capacity * 2;
    }
    if (next_capacity <= child_slot) next_capacity = child_slot + 1;
    nodes_.reserve(next_capacity);
  }
  const auto inserted = id_to_slot_.emplace(frame_id, child_slot);
  if (!inserted.second) throw std::invalid_argument("Duplicate tail anchor ID");
  nodes_.push_back(std::move(node));
  return child;
}

std::optional<TailAnchorLookup> TailAnchorIndex::LookupTail(
    int frame_id, int prepared_through_frame_id,
    MapCoordinateEpoch base_epoch) const {
  if (prepared_through_frame_id < -1)
    throw std::invalid_argument("Prepared frame prefix must be at least -1");
  ValidateEpoch(base_epoch);
  const auto tail_it = id_to_slot_.find(frame_id);
  if (tail_it == id_to_slot_.end())
    throw std::invalid_argument("Tail anchor ID is unknown");
  size_t current_slot = tail_it->second;
  const Node& tail = *nodes_[current_slot];
  if (frame_id <= prepared_through_frame_id)
    throw std::invalid_argument("Tail anchor is already in prepared prefix");
  if (base_epoch.session != nodes_.front()->basis.epoch.session ||
      tail.basis.epoch.session != base_epoch.session)
    throw std::invalid_argument("Tail anchor query sessions do not match");
  if (tail.basis.epoch.global_epoch != base_epoch.global_epoch)
    throw std::invalid_argument("Tail anchor was born outside the base epoch");

  size_t probes = 0;
  for (size_t level = tail.jumps.size(); level > 0; --level) {
    const size_t jump_level = level - 1;
    ++probes;
    const Node& current = *nodes_[current_slot];
    if (jump_level >= current.jumps.size()) continue;
    const Node::Jump& jump = current.jumps[jump_level];
    const Node& ancestor = *nodes_[jump.ancestor_slot];
    if (ancestor.basis.anchor_id > prepared_through_frame_id) {
      if (jump.minimum_birth_epoch != base_epoch.global_epoch)
        throw std::invalid_argument(
            "Uncovered tail ancestry was born outside the base epoch");
      current_slot = jump.ancestor_slot;
    }
  }

  const Node& first_uncovered = *nodes_[current_slot];
  if (first_uncovered.basis.epoch.global_epoch != base_epoch.global_epoch)
    throw std::invalid_argument(
        "Uncovered tail ancestry was born outside the base epoch");
  TailAnchorLookup result;
  result.tail_basis_at_birth = tail.basis;
  result.jump_table_probes = probes;
  if (first_uncovered.parent_slot == kNoSlot) return std::nullopt;
  const Node& prepared = *nodes_[first_uncovered.parent_slot];
  if (prepared.basis.anchor_id > prepared_through_frame_id)
    throw std::logic_error("Tail anchor search did not reach prepared prefix");
  result.prepared_ancestor_id = prepared.basis.anchor_id;
  return result;
}

size_t TailAnchorIndex::size() const noexcept { return nodes_.size(); }
}  // namespace keyframe
