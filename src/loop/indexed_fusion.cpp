#include <algorithm>
#include <cmath>
#include <limits>
#include <set>
#include <stdexcept>
#include <utility>

#include "extras/vslam_keyframe_localization/indexed_fusion_internal.h"

namespace keyframe {
namespace {
void ValidateTargetInfo(ObservationFrameInfo info,
                        MapCoordinateEpoch base_epoch, uint64_t commit_seq) {
  if (base_epoch.session == 0 || info.session != base_epoch.session ||
      info.frame_id < 0 || info.last_seq == 0 || info.revision == 0 ||
      info.last_seq > commit_seq) {
    throw std::invalid_argument("target frame metadata is invalid");
  }
}

bool IsTargetObservationValid(const Observation& observation,
                              size_t point_count) {
  return observation.point >= 0 &&
         static_cast<size_t>(observation.point) < point_count &&
         std::isfinite(observation.pixel.x) &&
         std::isfinite(observation.pixel.y) &&
         std::isfinite(observation.right) &&
         std::isfinite(observation.right_y) &&
         std::isfinite(observation.weight);
}

bool IsOriginalMatchValid(const Observation& observation, size_t point_count) {
  return observation.point >= 0 &&
         static_cast<size_t>(observation.point) < point_count &&
         std::isfinite(observation.pixel.x) &&
         std::isfinite(observation.pixel.y) &&
         std::isfinite(observation.right) && observation.right >= 0;
}

std::vector<Observation> CanonicalTarget(
    const std::vector<Observation>& observations, AliasBuilder& aliases) {
  std::vector<Observation> result;
  result.reserve(observations.size());
  std::set<int> used;
  for (Observation observation : observations) {
    observation.point = aliases.Canonical(observation.point);
    if (used.insert(observation.point).second) result.push_back(observation);
  }
  return result;
}

bool HasTargetClass(const std::vector<Observation>& target, int point,
                    AliasBuilder& aliases) {
  const int representative = aliases.Canonical(point);
  return std::any_of(target.begin(), target.end(),
                     [&](const Observation& item) {
                       return aliases.Canonical(item.point) == representative;
                     });
}

bool Intersects(const std::vector<int>& first, const std::vector<int>& second) {
  size_t left = 0;
  size_t right = 0;
  while (left < first.size() && right < second.size()) {
    if (first[left] == second[right]) return true;
    if (first[left] < second[right])
      ++left;
    else
      ++right;
  }
  return false;
}

void AppendUnique(std::vector<int>& values, int value) {
  const auto position = std::lower_bound(values.begin(), values.end(), value);
  if (position == values.end() || *position != value)
    values.insert(position, value);
}
}  // namespace

IndexedFusionResult::IndexedFusionResult(std::unique_ptr<Impl> impl)
    : impl_(std::move(impl)) {}
IndexedFusionResult::~IndexedFusionResult() = default;
MapCoordinateEpoch IndexedFusionResult::base_epoch() const noexcept {
  return impl_->base_epoch;
}
MapCoordinateEpoch IndexedFusionResult::target_epoch() const noexcept {
  return impl_->target_epoch;
}
uint64_t IndexedFusionResult::commit_seq() const noexcept {
  return impl_->commit_seq;
}
ObservationFrameInfo IndexedFusionResult::target_info() const noexcept {
  return impl_->target_info;
}
MapFusionResult IndexedFusionResult::counters() const noexcept {
  return impl_->counters;
}
size_t IndexedFusionResult::target_size() const noexcept {
  return impl_->target.size();
}
Observation IndexedFusionResult::TargetAt(size_t ordinal) const {
  return impl_->target.at(ordinal);
}
size_t IndexedFusionResult::decision_count() const noexcept {
  return impl_->decisions.size();
}
IndexedFusionDecision IndexedFusionResult::DecisionAt(size_t ordinal) const {
  return impl_->decisions.at(ordinal);
}
std::vector<AliasUnion> IndexedFusionResult::AcceptedUnions() const {
  return impl_->unions;
}
size_t IndexedFusionResult::affected_class_count() const noexcept {
  return impl_->affected.size();
}
IndexedFusionClass IndexedFusionResult::AffectedClassAt(size_t ordinal) const {
  return impl_->affected.at(ordinal);
}
int IndexedFusionResult::Canonical(int point) const {
  return impl_->aliases->Canonical(point);
}
std::vector<int> IndexedFusionResult::Members(int point) const {
  return impl_->aliases->Members(point);
}

std::unique_ptr<const IndexedFusionResult> PrepareIndexedFusion(
    std::shared_ptr<const AliasRevision> base, uint64_t commit_seq,
    ObservationFrameInfo target_info,
    const std::vector<Observation>& target_observations, size_t point_count,
    const std::vector<Observation>& original_matches,
    const FusionObservationLookup& lookup) {
  if (!base) throw std::invalid_argument("alias base is null");
  if (!base->materialized())
    throw std::invalid_argument("alias base must be materialized");
  if (base->epoch().global_epoch == std::numeric_limits<uint64_t>::max())
    throw std::overflow_error("alias epoch cannot advance");
  if (commit_seq == 0) throw std::invalid_argument("commit sequence is zero");
  if (point_count > static_cast<size_t>(std::numeric_limits<int>::max()) + 1U)
    throw std::invalid_argument("point count exceeds stable ID range");
  if (base->known_max_id() >= 0 &&
      static_cast<size_t>(base->known_max_id()) >= point_count)
    throw std::invalid_argument("alias base contains an out-of-range ID");
  ValidateTargetInfo(target_info, base->epoch(), commit_seq);
  if (!lookup.raw_observers || !lookup.frame_info)
    throw std::invalid_argument("observer callbacks are required");
  for (const Observation& observation : target_observations) {
    if (!IsTargetObservationValid(observation, point_count))
      throw std::invalid_argument("target observation payload is invalid");
  }

  IndexedObserverState observers(lookup, target_info, commit_seq);
  AliasBuilder aliases(base);
  std::vector<Observation> target =
      CanonicalTarget(target_observations, aliases);
  auto result = std::make_unique<IndexedFusionResult::Impl>();
  result->base_epoch = base->epoch();
  result->target_epoch = base->epoch();
  ++result->target_epoch.global_epoch;
  result->commit_seq = commit_seq;
  result->target_info = target_info;
  result->target = std::move(target);
  result->decisions.reserve(original_matches.size());
  std::set<int> affected_points;

  for (size_t ordinal = 0; ordinal < original_matches.size(); ++ordinal) {
    const Observation original = original_matches[ordinal];
    IndexedFusionDecision decision;
    decision.input_ordinal = ordinal;
    decision.original_match = original;
    decision.effective_match = original;
    if (!IsOriginalMatchValid(original, point_count)) {
      result->decisions.push_back(decision);
      continue;
    }

    Observation match = original;
    match.point = aliases.Canonical(match.point);
    decision.effective_match = match;
    auto closest = result->target.end();
    size_t closest_index = 0;
    double distance = 2;
    bool present = false;
    for (auto it = result->target.begin(); it != result->target.end(); ++it) {
      if (aliases.Canonical(it->point) == match.point) {
        present = true;
        break;
      }
      const double candidate = cv::norm(it->pixel - match.pixel);
      if (candidate < distance) {
        closest = it;
        closest_index = static_cast<size_t>(it - result->target.begin());
        distance = candidate;
      }
    }
    if (present) {
      decision.kind = IndexedFusionDecisionKind::kPresent;
      result->decisions.push_back(decision);
      continue;
    }

    if (closest != result->target.end()) {
      const int other = aliases.Canonical(closest->point);
      if (distance > 1.5 || closest->right < 0 ||
          std::abs(closest->right - match.right) > 1.5) {
        decision.kind = IndexedFusionDecisionKind::kPixelConflict;
        ++result->counters.conflicts;
        result->decisions.push_back(decision);
        continue;
      }

      const std::vector<int>& first_observers =
          observers.NonTargetObservers(match.point, aliases);
      const std::vector<int>& second_observers =
          observers.NonTargetObservers(other, aliases);
      if (Intersects(first_observers, second_observers)) {
        decision.kind = IndexedFusionDecisionKind::kObserverConflict;
        ++result->counters.conflicts;
        result->decisions.push_back(decision);
        continue;
      }

      const auto united = aliases.Unite(match.point, other);
      if (!united)
        throw std::logic_error("distinct target classes did not unite");
      observers.MergeClasses(united->keep, united->retire);
      decision.kind = IndexedFusionDecisionKind::kMerged;
      decision.keep = united->keep;
      decision.retire = united->retire;
      decision.target_ordinal = static_cast<int>(closest_index);
      match.point = united->keep;
      decision.effective_match = match;
      *closest = match;
      result->unions.push_back(*united);
      affected_points.insert(united->keep);
      affected_points.insert(united->retire);
      ++result->counters.merged;
    } else {
      decision.kind = IndexedFusionDecisionKind::kAdded;
      decision.target_ordinal = static_cast<int>(result->target.size());
      result->target.push_back(match);
      affected_points.insert(match.point);
      ++result->counters.added;
    }
    result->decisions.push_back(decision);
  }

  result->target = CanonicalTarget(result->target, aliases);
  std::set<int> final_affected;
  for (int point : affected_points)
    final_affected.insert(aliases.Canonical(point));
  for (int representative : final_affected) {
    IndexedFusionClass output;
    output.representative = representative;
    output.observer_frames =
        observers.NonTargetObservers(representative, aliases);
    if (HasTargetClass(result->target, representative, aliases))
      AppendUnique(output.observer_frames, target_info.frame_id);
    for (int frame_id : output.observer_frames) {
      const ObservationFrameInfo info = observers.FrameInfo(frame_id);
      if (info.keyframe &&
          (!output.first_keyframe || frame_id < *output.first_keyframe)) {
        output.first_keyframe = frame_id;
      }
    }
    result->affected.push_back(std::move(output));
  }
  result->aliases = aliases.Freeze();
  return std::unique_ptr<const IndexedFusionResult>(
      new IndexedFusionResult(std::move(result)));
}

std::shared_ptr<const AliasRevision> MaterializeIndexedFusionAliases(
    const IndexedFusionResult& result) {
  return MaterializeAliases(result.impl_->aliases);
}
}  // namespace keyframe
