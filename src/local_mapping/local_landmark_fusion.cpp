#include "extras/vslam_keyframe_localization/local_landmark_fusion.h"

#include <algorithm>
#include <iterator>
#include <map>
#include <set>
#include <stdexcept>
#include <unordered_set>

#include "extras/vslam_keyframe_localization/keyframe_neighborhood.h"

namespace keyframe {
namespace {
constexpr size_t kCandidateFrames = 8;
constexpr size_t kSelectedNeighbors = 2;
constexpr size_t kNeighborhoodScans = 2048;
constexpr size_t kFeaturesPerFrame = 256;
constexpr size_t kPairChecks = 4096;
constexpr size_t kPairsPerCommit = 16;
constexpr size_t kObserversPerPoint = 24;
constexpr size_t kObservationScans = 24000;
// AliasRevision materializes existing classes on each commit. Bound that
// maintenance separately from frame/measurement scans in this online pass.
constexpr uint64_t kAliasCommitLimit = 256;
constexpr double kMaxDistanceSquared = .02 * .02;

bool ValidPoint(const LocalMapReadView& map, int id) {
  return id >= 0 && static_cast<size_t>(id) < map.points.size() &&
         map.points[id].position.allFinite();
}

bool SharedObserver(const std::vector<int>& first,
                    const std::vector<int>& second) {
  size_t a = 0, b = 0;
  while (a < first.size() && b < second.size()) {
    if (first[a] == second[b]) return true;
    if (first[a] < second[b])
      ++a;
    else
      ++b;
  }
  return false;
}

bool SameCurrentToken(const LocalMapToken& source, const LocalMapToken& live) {
  return source.session == live.session && source.revision == live.revision &&
         source.geometry_generation == live.geometry_generation &&
         source.reference_frame == live.reference_frame &&
         source.reference_timestamp == live.reference_timestamp &&
         source.calibration_version == live.calibration_version &&
         source.noise_version == live.noise_version;
}
}  // namespace

LocalLandmarkFusionProposal ProposeLocalLandmarkFusion(
    LocalMapReadView map, const std::shared_ptr<const AliasRevision>& aliases,
    size_t cursor) {
  LocalLandmarkFusionProposal result;
  if (map.keyframes.size() < 2 || map.frames.empty() ||
      map.keyframes.back() != map.frames.back().id ||
      (aliases && aliases->epoch().global_epoch >= kAliasCommitLimit))
    return result;
  const auto& current = map.frames.back();
  const auto canonical = [&](int id) {
    return aliases && id >= 0 ? aliases->Canonical(id) : id;
  };
  const auto collect = [&](const StereoFrame& frame, size_t offset) {
    std::vector<int> ids;
    std::unordered_set<int> seen;
    const auto count = frame.observations.size();
    const size_t scan = std::min(count, kFeaturesPerFrame);
    if (!scan) return ids;
    size_t index = offset % count;
    for (size_t i = 0; i < scan; ++i) {
      const int id = canonical(frame.observations[index].point);
      if (ValidPoint(map, id) && seen.insert(id).second) ids.push_back(id);
      if (++index == count) index = 0;
    }
    return ids;
  };
  const auto current_ids = collect(current, cursor);
  const std::unordered_set<int> current_seen(current_ids.begin(),
                                             current_ids.end());
  if (current_ids.empty()) return result;
  const auto center = current.pose.Center();
  std::vector<const StereoFrame*> history;
  const size_t count = std::min(map.keyframes.size() - 1, kCandidateFrames);
  for (size_t i = map.keyframes.size() - 1 - count;
       i + 1 < map.keyframes.size(); ++i) {
    const int id = map.keyframes[i];
    if (id >= 0 && static_cast<size_t>(id) < map.frames.size())
      history.push_back(&map.frames[id]);
  }
  result.candidate_frames = history.size();
  const auto ranking = RankKeyframeNeighborhood(
      history, kNeighborhoodScans, LocalBaNeighborhood::kCovisibility,
      [&](int id) -> std::optional<NeighborhoodReference> {
        id = canonical(id);
        if (!current_seen.count(id)) return {};
        return NeighborhoodReference{id, map.points[id].position, center};
      },
      false);
  result.neighborhood_scans = ranking.scanned_observations;
  std::vector<int> history_ids;
  std::unordered_set<int> history_seen;
  for (size_t i = 0;
       i < std::min(kSelectedNeighbors, ranking.ranked_ids.size()); ++i)
    for (int id : collect(map.frames[ranking.ranked_ids[i]], cursor))
      if (!current_seen.count(id) && history_seen.insert(id).second)
        history_ids.push_back(id);
  if (history_ids.empty()) return result;
  const size_t combinations = current_ids.size() * history_ids.size();
  const size_t budget = std::min(combinations, kPairChecks);
  const size_t start = cursor % combinations;
  std::set<std::pair<int, int>> known;
  while (result.pair_checks < budget && result.pairs.size() < kPairsPerCommit) {
    const size_t index = (start + result.pair_checks++) % combinations;
    const int a = current_ids[index / history_ids.size()];
    const int b = history_ids[index % history_ids.size()];
    if ((map.points[a].position - map.points[b].position).squaredNorm() >
        kMaxDistanceSquared)
      continue;
    const auto pair = std::minmax(a, b);
    if (known.emplace(pair.first, pair.second).second)
      result.pairs.emplace_back(pair.first, pair.second);
  }
  result.next_cursor = cursor + result.pair_checks;
  result.budget_exhausted =
      ranking.scan_truncated || result.pair_checks < combinations;
  return result;
}

std::shared_ptr<const AliasRevision> LocalMappingBackend::LocalLandmarkAliases()
    const {
  CheckAvailable();
  return local_landmark_aliases_;
}

size_t LocalMappingBackend::CommitLocalLandmarkFusion(
    const LocalMapToken& source,
    const std::vector<std::pair<int, int>>& pairs) {
  CheckAvailable();
  if (pending_ || !SameCurrentToken(source, token_))
    throw std::invalid_argument("Stale local landmark fusion source");
  if (!retire_orphans_ || pairs.empty() || keyframes_.size() < 2 ||
      keyframes_.back() != token_.reference_frame ||
      (local_landmark_aliases_ &&
       local_landmark_aliases_->epoch().global_epoch >= kAliasCommitLimit))
    return 0;

  const auto map = Read();
  const ObservationReadView old(observation_root_, &observations_);
  const auto canonical = [&](int id) {
    return local_landmark_aliases_ && id >= 0
               ? local_landmark_aliases_->Canonical(id)
               : id;
  };
  const auto key_support = [&](const std::vector<int>& observers) {
    return std::count_if(observers.begin(), observers.end(),
                         [&](int id) { return frames_[id].keyframe; });
  };
  const auto connects_local_keyframes = [&](const std::vector<int>& a,
                                            const std::vector<int>& b) {
    const auto recent_begin =
        keyframes_.end() - std::min(keyframes_.size(), kCandidateFrames + 1);
    if (std::binary_search(a.begin(), a.end(), keyframes_.back()))
      return std::any_of(recent_begin, keyframes_.end() - 1, [&](int id) {
        return std::binary_search(b.begin(), b.end(), id);
      });
    return std::binary_search(b.begin(), b.end(), keyframes_.back()) &&
           std::any_of(recent_begin, keyframes_.end() - 1, [&](int id) {
             return std::binary_search(a.begin(), a.end(), id);
           });
  };
  size_t scans = 0;
  const auto factors_agree = [&](int point, const std::vector<int>& observers,
                                 const Landmark& representative) {
    for (int frame : observers) {
      const auto& f = frames_[frame];
      if (f.observations.size() > kObservationScans - scans) return false;
      scans += f.observations.size();
      size_t count = 0;
      for (const auto& observation : f.observations) {
        if (observation.point != point) continue;
        if (++count > 1 ||
            !factory_->Inlier(f.pose, observation, representative, 3.5))
          return false;
      }
      if (count != 1) return false;
    }
    return true;
  };

  std::map<int, StereoFrame> staged;
  std::unordered_set<int> used;
  std::vector<AliasUnion> accepted;
  for (size_t i = 0; i < std::min(pairs.size(), kPairsPerCommit); ++i) {
    int keep = canonical(pairs[i].first), remove = canonical(pairs[i].second);
    if (keep > remove) std::swap(keep, remove);
    if (keep == remove || !ValidPoint(map, keep) || !ValidPoint(map, remove) ||
        used.count(keep) || used.count(remove) || landmarks_.retired_[keep] ||
        landmarks_.retired_[remove] ||
        landmarks_.origins_[keep].birth_keyframe < 0 ||
        landmarks_.origins_[remove].birth_keyframe < 0 ||
        (points_[keep].position - points_[remove].position).squaredNorm() >
            kMaxDistanceSquared)
      continue;
    const auto a = old.BoundedRawObservers(keep, kObserversPerPoint);
    const auto b = old.BoundedRawObservers(remove, kObserversPerPoint);
    if (!a || !b || key_support(*a) < 2 || key_support(*b) < 2 ||
        !connects_local_keyframes(*a, *b) || SharedObserver(*a, *b) ||
        !factors_agree(keep, *a, points_[keep]) ||
        !factors_agree(remove, *b, points_[keep]))
      continue;

    for (int id : *b) {
      auto found = staged.find(id);
      if (found == staged.end()) found = staged.emplace(id, frames_[id]).first;
      for (auto& observation : found->second.observations)
        if (observation.point == remove) observation.point = keep;
    }
    accepted.push_back({keep, remove});
    used.insert(keep);
    used.insert(remove);
  }
  if (accepted.empty()) return 0;

  AliasBuilder builder(local_landmark_aliases_
                           ? local_landmark_aliases_
                           : MakeIdentityAliases({token_.session, 0}));
  for (const auto& pair : accepted) builder.Unite(pair.keep, pair.retire);
  auto aliases = MaterializeAliases(builder.Freeze());
  std::vector<FrozenObservationFrame> replacements;
  replacements.reserve(staged.size());
  size_t observation_count = 0;
  for (const auto& [id, frame] : staged) {
    observation_count += frame.observations.size();
    replacements.push_back(FreezeObservations(frame));
  }

  // All allocations and validations precede publication. The remaining
  // assignments preserve frame and point slots and cannot allocate.
  PreparedObservationWrite write(observations_, std::move(replacements));
  write.Commit();
  for (auto& [id, frame] : staged)
    frames_[id].observations.swap(frame.observations);
  for (const auto& pair : accepted)
    points_[pair.retire].position = points_[pair.keep].position;
  local_landmark_aliases_ = std::move(aliases);
  RecordObservationUpdate(staged.size(), observation_count);
  Advance(true);
  return accepted.size();
}
}  // namespace keyframe
