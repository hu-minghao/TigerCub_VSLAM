#include <algorithm>
#include <limits>
#include <map>
#include <stdexcept>
#include <utility>

#include "extras/vslam_keyframe_localization/aliases_internal.h"

namespace keyframe {
int SparseRoot(const std::map<int, AliasNode>& nodes, int key) {
  auto found = nodes.find(key);
  if (found == nodes.end()) return key;
  while (found->second.parent != key) {
    key = found->second.parent;
    found = nodes.find(key);
  }
  return key;
}

AliasBuilder::AliasBuilder(std::shared_ptr<const AliasRevision> base)
    : impl_(std::make_unique<Impl>()) {
  if (!base) throw std::invalid_argument("alias base is null");
  if (!base->materialized())
    throw std::invalid_argument("alias base must be materialized");
  if (base->epoch().global_epoch == std::numeric_limits<uint64_t>::max())
    throw std::overflow_error("alias epoch cannot advance");
  impl_->known_max_id = base->known_max_id();
  impl_->base = std::move(base);
}

AliasBuilder::~AliasBuilder() = default;

namespace {
AliasNode NewNode(int base_class) {
  AliasNode node;
  node.parent = base_class;
  node.minimum = base_class;
  node.base_classes.push_back(base_class);
  return node;
}
}  // namespace

int AliasBuilder::Canonical(int point) const {
  if (impl_->closed) throw std::logic_error("alias builder is closed");
  if (point < 0) throw std::invalid_argument("alias point ID is negative");
  const int base_class = impl_->base->Canonical(point);
  const auto found = impl_->nodes.find(base_class);
  if (found == impl_->nodes.end()) return base_class;
  return impl_->nodes.at(SparseRoot(impl_->nodes, base_class)).minimum;
}

std::vector<int> AliasBuilder::Members(int point) const {
  if (impl_->closed) throw std::logic_error("alias builder is closed");
  if (point < 0) throw std::invalid_argument("alias point ID is negative");
  const int base_class = impl_->base->Canonical(point);
  if (impl_->nodes.find(base_class) == impl_->nodes.end())
    return impl_->base->Members(point);
  const int root = SparseRoot(impl_->nodes, base_class);
  std::vector<int> members;
  for (int member_class : impl_->nodes.at(root).base_classes) {
    auto part = impl_->base->Members(member_class);
    members.insert(members.end(), part.begin(), part.end());
  }
  std::sort(members.begin(), members.end());
  return members;
}

std::optional<AliasUnion> AliasBuilder::Unite(int first, int second) {
  if (impl_->closed) throw std::logic_error("alias builder is closed");
  if (first < 0 || second < 0)
    throw std::invalid_argument("alias point ID is negative");
  const int first_class = impl_->base->Canonical(first);
  const int second_class = impl_->base->Canonical(second);
  const int first_root = SparseRoot(impl_->nodes, first_class);
  const int second_root = SparseRoot(impl_->nodes, second_class);
  if (first_root == second_root) return std::nullopt;

  std::map<int, AliasNode> staged;
  if (impl_->nodes.find(first_class) == impl_->nodes.end())
    staged.emplace(first_class, NewNode(first_class));
  if (impl_->nodes.find(second_class) == impl_->nodes.end())
    staged.emplace(second_class, NewNode(second_class));
  while (!staged.empty()) {
    auto handle = staged.extract(staged.begin());
    impl_->nodes.insert(std::move(handle));
  }

  const int first_leader = SparseRoot(impl_->nodes, first_class);
  const int second_leader = SparseRoot(impl_->nodes, second_class);
  auto& first_node = impl_->nodes.at(first_leader);
  auto& second_node = impl_->nodes.at(second_leader);
  int winner = first_leader;
  int loser = second_leader;
  if (first_node.rank < second_node.rank ||
      (first_node.rank == second_node.rank && first_leader > second_leader)) {
    winner = second_leader;
    loser = first_leader;
  }
  auto& winner_node = impl_->nodes.at(winner);
  auto& loser_node = impl_->nodes.at(loser);
  const int keep = std::min(winner_node.minimum, loser_node.minimum);
  const int retire = std::max(winner_node.minimum, loser_node.minimum);
  winner_node.base_classes.splice(winner_node.base_classes.end(),
                                  loser_node.base_classes);
  loser_node.parent = winner;
  winner_node.minimum = keep;
  if (first_node.rank == second_node.rank) ++winner_node.rank;
  impl_->known_max_id = std::max(impl_->known_max_id, std::max(first, second));
  return AliasUnion{keep, retire};
}

std::shared_ptr<const AliasRevision> AliasBuilder::Freeze() {
  if (impl_->closed) throw std::logic_error("alias builder is closed");
  auto revision = std::make_unique<AliasRevision::Impl>();
  revision->base = impl_->base;
  revision->epoch = impl_->base->epoch();
  ++revision->epoch.global_epoch;
  revision->materialized = false;
  revision->known_max_id = impl_->known_max_id;
  auto candidate =
      std::shared_ptr<AliasRevision>(new AliasRevision(std::move(revision)));
  candidate->impl_->nodes.swap(impl_->nodes);
  impl_->closed = true;
  return candidate;
}
}  // namespace keyframe
