#include "extras/vslam_keyframe_localization/aliases.h"

#include <algorithm>
#include <limits>
#include <map>
#include <stdexcept>

#include "extras/vslam_keyframe_localization/aliases_internal.h"

namespace keyframe {
AliasRevision::AliasRevision(std::unique_ptr<Impl> impl)
    : impl_(std::move(impl)) {}

AliasRevision::~AliasRevision() = default;

MapCoordinateEpoch AliasRevision::epoch() const noexcept {
  return impl_->epoch;
}

bool AliasRevision::materialized() const noexcept {
  return impl_->materialized;
}

int AliasRevision::known_max_id() const noexcept { return impl_->known_max_id; }

int AliasRevision::Canonical(int point) const {
  if (point < 0) throw std::invalid_argument("alias point ID is negative");
  if (!impl_->materialized) {
    const int base_class = impl_->base->Canonical(point);
    const auto found = impl_->nodes.find(base_class);
    if (found == impl_->nodes.end()) return base_class;
    return impl_->nodes.at(SparseRoot(impl_->nodes, base_class)).minimum;
  }
  const auto found = impl_->id_to_min.find(point);
  return found == impl_->id_to_min.end() ? point : found->second;
}

std::vector<int> AliasRevision::Members(int point) const {
  if (point < 0) throw std::invalid_argument("alias point ID is negative");
  if (!impl_->materialized) {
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
  const int minimum = Canonical(point);
  const auto found = impl_->members_by_min.find(minimum);
  if (found != impl_->members_by_min.end()) return found->second;
  return {point};
}

std::shared_ptr<const AliasRevision> MakeIdentityAliases(
    MapCoordinateEpoch epoch) {
  if (epoch.session == 0)
    throw std::invalid_argument("alias epoch session must be nonzero");
  auto impl = std::make_unique<AliasRevision::Impl>();
  impl->epoch = epoch;
  return std::shared_ptr<const AliasRevision>(
      new AliasRevision(std::move(impl)));
}

std::shared_ptr<const AliasRevision> MaterializeAliases(
    std::shared_ptr<const AliasRevision> revision) {
  if (!revision) throw std::invalid_argument("alias revision is null");
  if (revision->impl_->materialized) return revision;

  const auto& sparse = *revision->impl_;
  auto result = std::make_unique<AliasRevision::Impl>();
  result->epoch = sparse.epoch;
  std::map<int, std::vector<int>> grouped;
  for (const auto& retained : sparse.base->impl_->id_to_min) {
    const int point = retained.first;
    grouped[revision->Canonical(point)].push_back(point);
  }
  for (const auto& node : sparse.nodes) {
    const int root = SparseRoot(sparse.nodes, node.first);
    if (root != node.first) continue;
    for (int base_class : node.second.base_classes) {
      for (int point : sparse.base->Members(base_class))
        grouped[node.second.minimum].push_back(point);
    }
  }
  for (auto& entry : grouped) {
    auto& members = entry.second;
    std::sort(members.begin(), members.end());
    members.erase(std::unique(members.begin(), members.end()), members.end());
    if (members.size() < 2) continue;
    const int minimum = members.front();
    result->members_by_min.emplace(minimum, members);
    for (int point : members) result->id_to_min.emplace(point, minimum);
    result->known_max_id = std::max(result->known_max_id, members.back());
  }
  return std::shared_ptr<const AliasRevision>(
      new AliasRevision(std::move(result)));
}
}  // namespace keyframe
