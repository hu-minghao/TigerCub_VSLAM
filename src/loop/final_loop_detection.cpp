#include "extras/vslam_keyframe_localization/final_loop_detection.h"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <list>
#include <optional>
#include <stdexcept>
#include <tuple>
#include <utility>

#include "extras/vslam_keyframe_localization/async_loop_session.h"
#include "extras/vslam_keyframe_localization/local_mapping_backend.h"
#include "extras/vslam_keyframe_localization/loop_bow.h"
#include "extras/vslam_keyframe_localization/loop_place_index.h"

namespace keyframe {
namespace {
constexpr int kEvidenceRadius = 8;
constexpr int kRevisitRadius = 18;
constexpr std::size_t kRecentOrdinalWindow = 50;
constexpr std::size_t kStrongCovisibilityPoints = 30;
constexpr std::size_t kMaxCandidatesPerKeyframe = 10;
constexpr std::size_t kGeometryCacheKeyframes = 48;
constexpr int kGeometryChecksPerRevisit = 12;
constexpr int kGeometryChecksTotal = 320;
constexpr int kSupportChecksPerPrimary = 4;

struct Endpoints {
  int reference = -1;
  int current = -1;
};

bool Nearby(Endpoints first, Endpoints second, int radius) {
  return std::abs(first.reference - second.reference) <= radius &&
         std::abs(first.current - second.current) <= radius;
}

bool Independent(Endpoints first, Endpoints second) {
  return first.reference != second.reference && first.current != second.current;
}

int Node(const std::vector<int>& ids, int frame) {
  const auto it = std::lower_bound(ids.begin(), ids.end(), frame);
  return it != ids.end() && *it == frame ? static_cast<int>(it - ids.begin())
                                         : -1;
}

bool AlreadyCovered(Endpoints candidate,
                    const std::vector<StereoPoseGraphEdge>& online_edges) {
  return std::any_of(online_edges.begin(), online_edges.end(),
                     [&](const StereoPoseGraphEdge& edge) {
                       return edge.loop &&
                              Nearby(candidate, {edge.from, edge.to},
                                     kRevisitRadius);
                     });
}

int AssociatedPairCount(const LoopGeometryResult& loop) {
  return std::count_if(
      loop.pairs.begin(), loop.pairs.end(), [](const auto& pair) {
        return pair.reference_point >= 0 && pair.current_point >= 0;
      });
}

struct VerifiedCandidate {
  Endpoints endpoints;
  LoopGeometryResult geometry;
  int associated_pairs = 0;
};

bool Consistent(const VerifiedCandidate& candidate,
                const VerifiedCandidate& evidence,
                const std::vector<CameraPose>& poses) {
  return CompareLoopEvidence(candidate.geometry.current_from_reference,
                             evidence.geometry.current_from_reference,
                             poses.at(candidate.endpoints.reference),
                             poses.at(candidate.endpoints.current),
                             poses.at(evidence.endpoints.reference),
                             poses.at(evidence.endpoints.current))
      .consistent;
}
const VerifiedCandidate* ClosestEvidence(
    const VerifiedCandidate& candidate,
    const std::vector<VerifiedCandidate>& candidates) {
  const VerifiedCandidate* closest = nullptr;
  int closest_distance = 2 * kEvidenceRadius + 1;
  for (const auto& support : candidates) {
    if (!Independent(candidate.endpoints, support.endpoints) ||
        !Nearby(candidate.endpoints, support.endpoints, kEvidenceRadius))
      continue;
    const int distance =
        std::abs(candidate.endpoints.reference - support.endpoints.reference) +
        std::abs(candidate.endpoints.current - support.endpoints.current);
    if (distance < closest_distance) {
      closest = &support;
      closest_distance = distance;
    }
  }
  return closest;
}

std::optional<StereoImages> ReadImages(const EurocReader& reader, int frame) {
  try {
    return reader.Read(frame);
  } catch (const std::runtime_error&) {
    return std::nullopt;
  } catch (const cv::Exception&) {
    return std::nullopt;
  }
}

std::optional<StereoFrame> ReadFrame(const LocalMappingBackend& owner,
                                     const StereoMapFusion& fusion,
                                     const StereoFrame& stored) {
  StereoFrame frame = stored;
  try {
    if (auto archived = owner.LoadLoopArchiveEvidence(frame.id))
      frame.observations = std::move(*archived);
  } catch (const std::runtime_error&) {
    return std::nullopt;
  }
  fusion.Canonicalize(frame);
  return frame;
}

std::vector<int> PointIds(const StereoFrame& frame) {
  std::vector<int> ids;
  ids.reserve(frame.observations.size());
  for (const auto& observation : frame.observations)
    if (observation.point >= 0) ids.push_back(observation.point);
  std::sort(ids.begin(), ids.end());
  ids.erase(std::unique(ids.begin(), ids.end()), ids.end());
  return ids;
}

bool StronglyCovisible(const std::vector<int>& first,
                       const std::vector<int>& second) {
  auto left = first.begin();
  auto right = second.begin();
  std::size_t count = 0;
  while (left != first.end() && right != second.end()) {
    if (*left < *right) {
      ++left;
    } else if (*right < *left) {
      ++right;
    } else {
      if (++count >= kStrongCovisibilityPoints) return true;
      ++left;
      ++right;
    }
  }
  return false;
}

class FinalLoopFeatureCache {
 public:
  FinalLoopFeatureCache(const EurocReader& reader,
                        const LocalMappingBackend& owner,
                        const StereoMapFusion& fusion,
                        FeatureParallelExecutor& parallel, int feature_count)
      : reader_(reader),
        owner_(owner),
        fusion_(fusion),
        parallel_(parallel),
        feature_count_(feature_count) {}

  const LoopFeatures* Get(const StereoFrame& stored, int ordinal) {
    const auto found = std::find_if(
        entries_.begin(), entries_.end(),
        [&](const auto& entry) { return entry.first == stored.id; });
    if (found != entries_.end()) {
      entries_.splice(entries_.begin(), entries_, found);
      return entries_.front().second ? &*entries_.front().second : nullptr;
    }
    const auto frame = ReadFrame(owner_, fusion_, stored);
    const auto images = frame ? ReadImages(reader_, stored.id) : std::nullopt;
    std::optional<LoopFeatures> features;
    if (images) {
      features = ExtractLoopFeatures(
          reader_.camera(), *images, *frame, ordinal, &parallel_,
          feature_count_,
          reader_.imageMode() == StereoImageMode::kRawModel ? reader_.model()
                                                            : nullptr);
    }
    if (entries_.size() == kGeometryCacheKeyframes) entries_.pop_back();
    entries_.emplace_front(stored.id, std::move(features));
    return entries_.front().second ? &*entries_.front().second : nullptr;
  }

 private:
  const EurocReader& reader_;
  const LocalMappingBackend& owner_;
  const StereoMapFusion& fusion_;
  FeatureParallelExecutor& parallel_;
  int feature_count_;
  std::list<std::pair<int, std::optional<LoopFeatures>>> entries_;
};

bool HasAppearanceSupport(const std::vector<std::vector<LoopPlace>>& shortlists,
                          Endpoints endpoints) {
  const int first = std::max(0, endpoints.current - kEvidenceRadius);
  const int last = std::min(static_cast<int>(shortlists.size()) - 1,
                            endpoints.current + kEvidenceRadius);
  for (int current = first; current <= last; ++current) {
    if (current == endpoints.current) continue;
    for (const auto& candidate : shortlists[current])
      if (Independent(endpoints, {candidate.ordinal, current}) &&
          Nearby(endpoints, {candidate.ordinal, current}, kEvidenceRadius))
        return true;
  }
  return false;
}

}  // namespace

FinalLoopDetectionResult detail::SelectNovelFinalLoops(
    const std::vector<int>& keyframe_ids, const std::vector<CameraPose>& poses,
    const std::vector<StereoPoseGraphEdge>& online_edges,
    std::vector<LoopGeometryResult> verified) {
  if (poses.size() != keyframe_ids.size())
    throw std::invalid_argument("Final loop poses do not match keyframe IDs");

  FinalLoopDetectionResult result;
  std::vector<VerifiedCandidate> candidates;
  candidates.reserve(verified.size());
  for (auto& geometry : verified) {
    if (!geometry.accepted) continue;
    const Endpoints endpoints{Node(keyframe_ids, geometry.reference),
                              Node(keyframe_ids, geometry.current)};
    if (endpoints.reference < 0 || endpoints.reference >= endpoints.current)
      throw std::invalid_argument(
          "Final loop has unknown or unordered endpoints");
    if (AlreadyCovered(endpoints, online_edges)) {
      ++result.duplicate_pairs;
      continue;
    }
    const int associated = AssociatedPairCount(geometry);
    candidates.push_back({endpoints, std::move(geometry), associated});
  }
  std::stable_sort(
      candidates.begin(), candidates.end(),
      [](const VerifiedCandidate& left, const VerifiedCandidate& right) {
        return std::tie(left.associated_pairs, left.geometry.inliers,
                        left.geometry.constraint.coverage) >
               std::tie(right.associated_pairs, right.geometry.inliers,
                        right.geometry.constraint.coverage);
      });
  std::vector<Endpoints> selected;
  for (const auto& candidate : candidates) {
    const auto* evidence = ClosestEvidence(candidate, candidates);
    if (!evidence || !Consistent(candidate, *evidence, poses)) {
      ++result.unsupported_pairs;
      continue;
    }
    if (std::any_of(selected.begin(), selected.end(), [&](Endpoints other) {
          return Nearby(candidate.endpoints, other, kRevisitRadius);
        })) {
      ++result.duplicate_pairs;
      continue;
    }
    selected.push_back(candidate.endpoints);
    result.new_loops.push_back(candidate.geometry);
  }
  return result;
}

FinalLoopDetectionResult detail::VerifyFinalLoopGroups(
    const std::vector<int>& keyframe_ids, const std::vector<CameraPose>& poses,
    const std::vector<StereoPoseGraphEdge>& online_edges,
    std::vector<FinalLoopAppearancePair> candidates,
    const std::function<std::optional<LoopGeometryResult>(int, int)>& verify,
    const std::function<void(int, int)>& progress) {
  std::stable_sort(candidates.begin(), candidates.end(),
                   [](const auto& left, const auto& right) {
                     return left.score > right.score;
                   });
  FinalLoopDetectionResult result;
  struct Proposal {
    Endpoints endpoints;
    bool checked = false;
    bool retained = false;
    std::optional<VerifiedCandidate> evidence;
  };
  struct Revisit {
    Endpoints center;
    std::vector<size_t> ranked;
  };
  std::vector<Proposal> proposals;
  std::vector<Revisit> groups;
  std::vector<std::vector<size_t>> by_current(keyframe_ids.size());
  for (const auto& candidate : candidates) {
    const Endpoints endpoints{candidate.reference_node, candidate.current_node};
    if (AlreadyCovered(endpoints, online_edges)) {
      ++result.duplicate_pairs;
      continue;
    }
    auto group =
        std::find_if(groups.begin(), groups.end(), [&](const Revisit& g) {
          return Nearby(g.center, endpoints, kRevisitRadius);
        });
    if (group == groups.end()) {
      groups.push_back({endpoints, {}});
      group = std::prev(groups.end());
    }
    group->ranked.push_back(proposals.size());
    by_current.at(endpoints.current).push_back(proposals.size());
    proposals.push_back({endpoints, false, false, std::nullopt});
  }

  result.revisit_groups = groups.size();
  std::vector<Endpoints> confirmed;
  std::vector<LoopGeometryResult> verified;
  int total_remaining = kGeometryChecksTotal;
  for (size_t group_index = 0; group_index < groups.size(); ++group_index) {
    int remaining = std::min(kGeometryChecksPerRevisit, total_remaining);
    const auto check = [&](Proposal& proposal) -> const VerifiedCandidate* {
      if (!proposal.checked && remaining > 0) {
        --remaining;
        --total_remaining;
        proposal.checked = true;
        auto geometry =
            verify(proposal.endpoints.reference, proposal.endpoints.current);
        if (geometry) ++result.geometry_checks;
        if (geometry && geometry->accepted) {
          const int associated = AssociatedPairCount(*geometry);
          proposal.evidence = VerifiedCandidate{
              proposal.endpoints, std::move(*geometry), associated};
        }
      }
      return proposal.evidence ? &*proposal.evidence : nullptr;
    };
    const auto retain = [&](Proposal& proposal) {
      if (proposal.retained) return;
      verified.push_back(proposal.evidence->geometry);
      proposal.retained = true;
    };
    bool supported = false;
    for (size_t index : groups[group_index].ranked) {
      if (remaining == 0 || supported) break;
      auto& proposal = proposals[index];
      const Endpoints endpoints = proposal.endpoints;
      if (std::any_of(confirmed.begin(), confirmed.end(), [&](Endpoints prior) {
            return Nearby(prior, endpoints, kRevisitRadius);
          })) {
        ++result.duplicate_pairs;
        continue;
      }
      const auto* primary = check(proposal);
      if (!primary) continue;
      const int first = std::max(0, endpoints.current - kEvidenceRadius);
      const int last = std::min(static_cast<int>(by_current.size()) - 1,
                                endpoints.current + kEvidenceRadius);
      std::vector<size_t> nearby;
      for (int node = first; node <= last; ++node) {
        if (node == endpoints.current) continue;
        for (size_t neighbor : by_current[node]) {
          const auto other = proposals[neighbor].endpoints;
          if (Independent(endpoints, other) &&
              Nearby(endpoints, other, kEvidenceRadius))
            nearby.push_back(neighbor);
        }
      }
      // Proposal indices follow descending appearance score across groups.
      std::sort(nearby.begin(), nearby.end());
      int unchecked_supports = 0;
      for (size_t neighbor : nearby) {
        auto& supporting = proposals[neighbor];
        if (!supporting.checked &&
            ++unchecked_supports > kSupportChecksPerPrimary)
          continue;
        const auto* evidence = check(supporting);
        if (!evidence || !Consistent(*primary, *evidence, poses)) continue;
        retain(proposal);
        retain(supporting);
        if (primary->associated_pairs == 0 && evidence->associated_pairs == 0)
          continue;
        confirmed.push_back(endpoints);
        supported = true;
        break;
      }
      if (!supported) ++result.unsupported_pairs;
    }
    if (remaining == 0 && !supported) ++result.geometry_budget_groups;
    if (progress)
      progress(static_cast<int>(group_index + 1),
               static_cast<int>(groups.size()));
  }
  auto selection = SelectNovelFinalLoops(keyframe_ids, poses, online_edges,
                                         std::move(verified));
  result.new_loops = std::move(selection.new_loops);
  result.duplicate_pairs += selection.duplicate_pairs;
  result.unsupported_pairs += selection.unsupported_pairs;
  return result;
}

FinalLoopDetectionResult DetectFinalLoops(
    EurocReader& reader, LocalMappingBackend& owner,
    const AsyncLoopSession& online, const StereoConfig& config,
    const std::function<void()>& checkpoint,
    const std::function<void(int, int)>& progress) {
  FinalLoopDetectionResult result;
  if (!online.HasDetectionBackend()) return result;
  const auto map = owner.Read();
  if (map.keyframes.empty()) return result;
  if (map.keyframes != online.FinalGraphKeyframeIds())
    throw std::logic_error("Final loop graph does not cover the frozen map");
  const auto& online_edges = online.FinalGraphEdges();
  const auto& fusion = online.fusion();
  const auto token = owner.CurrentToken();
  const int count = static_cast<int>(map.keyframes.size());

  LoopVocabulary vocabulary(config.loop_vocabulary);
  LoopPlaceIndex index;
  std::vector<std::vector<LoopPlace>> shortlists(count);
  std::vector<std::vector<int>> point_ids(count);
  std::vector<CameraPose> poses;
  poses.reserve(count);
  for (int ordinal = 0; ordinal < count; ++ordinal) {
    if (checkpoint) checkpoint();
    const auto& stored = map.frames.at(map.keyframes[ordinal]);
    poses.push_back(stored.pose);
    const auto frame = ReadFrame(owner, fusion, stored);
    const auto images = frame ? ReadImages(reader, stored.id) : std::nullopt;
    if (images) {
      point_ids[ordinal] = PointIds(*frame);
      const auto words = vocabulary.Transform(ExtractLoopDescriptors(
          images->left, *frame, ordinal, config.loop_features));
      const auto candidates =
          index.Query(words, frame->timestamp, kMaxCandidatesPerKeyframe,
                      ordinal, kRecentOrdinalWindow);
      ++result.keyframes_queried;
      result.candidate_pairs += candidates.size();
      for (const auto& candidate : candidates) {
        const Endpoints endpoints{candidate.ordinal, ordinal};
        if (AlreadyCovered(endpoints, online_edges)) {
          ++result.duplicate_pairs;
        } else if (!StronglyCovisible(point_ids[candidate.ordinal],
                                      point_ids[ordinal])) {
          shortlists[ordinal].push_back(candidate);
        }
      }
      index.Insert(frame->id, ordinal, frame->timestamp, words);
    } else {
      ++result.unavailable_keyframes;
    }
    if (progress) progress(ordinal + 1, 2 * count);
  }

  FeatureParallelExecutor parallel(config.backend_threads);
  FinalLoopFeatureCache cache(reader, owner, fusion, parallel,
                              config.loop_features);
  std::vector<detail::FinalLoopAppearancePair> appearance;
  for (int ordinal = 0; ordinal < count; ++ordinal) {
    if (checkpoint) checkpoint();
    for (const auto& candidate : shortlists[ordinal])
      if (HasAppearanceSupport(shortlists, {candidate.ordinal, ordinal}))
        appearance.push_back({candidate.ordinal, ordinal, candidate.score});
  }
  const auto raw = reader.imageMode() == StereoImageMode::kRawModel
                       ? reader.model()
                       : nullptr;
  const auto verify =
      [&](int reference_node,
          int current_node) -> std::optional<LoopGeometryResult> {
    if (checkpoint) checkpoint();
    const auto* reference =
        cache.Get(map.frames.at(map.keyframes[reference_node]), reference_node);
    const auto* current =
        cache.Get(map.frames.at(map.keyframes[current_node]), current_node);
    if (!reference || !current) return std::nullopt;
    auto geometry = VerifyStereoLoop(reader.camera(), *reference, *current,
                                     fusion, checkpoint, &parallel, raw);
    geometry.constraint.session = token.session;
    geometry.constraint.map_revision = token.revision;
    geometry.constraint.geometry_generation = token.geometry_generation;
    geometry.constraint.camera_version = token.calibration_version;
    return geometry;
  };
  auto selection = detail::VerifyFinalLoopGroups(
      map.keyframes, poses, online_edges, std::move(appearance), verify,
      [&](int done, int total) {
        if (checkpoint) checkpoint();
        if (progress) progress(count + count * done / total, 2 * count);
      });
  if (progress) progress(2 * count, 2 * count);
  result.new_loops = std::move(selection.new_loops);
  result.duplicate_pairs += selection.duplicate_pairs;
  result.geometry_checks = selection.geometry_checks;
  result.revisit_groups = selection.revisit_groups;
  result.geometry_budget_groups = selection.geometry_budget_groups;
  result.unsupported_pairs = selection.unsupported_pairs;
  return result;
}

}  // namespace keyframe
