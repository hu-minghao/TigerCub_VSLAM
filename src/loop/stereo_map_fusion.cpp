#include "extras/vslam_keyframe_localization/stereo_map_fusion.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iterator>
#include <numeric>
#include <unordered_set>

namespace keyframe {
int StereoMapFusion::Root(int point) const {
  if (point < 0 || point >= static_cast<int>(parents_.size())) return point;
  while (parents_[point] != point) point = parents_[point];
  return point;
}
int StereoMapFusion::Representative(int point) const { return Root(point); }
void StereoMapFusion::Swap(StereoMapFusion& other) noexcept {
  parents_.swap(other.parents_);
}
void StereoMapFusion::Resize(size_t count) {
  const auto previous = parents_.size();
  if (count <= previous) return;
  parents_.resize(count);
  std::iota(parents_.begin() + previous, parents_.end(), previous);
}
void StereoMapFusion::Canonicalize(StereoFrame& frame) const {
  std::unordered_set<int> used;
  auto& observations = frame.observations;
  for (auto& observation : observations)
    observation.point = Root(observation.point);
  observations.erase(
      std::remove_if(observations.begin(), observations.end(),
                     [&](const Observation& observation) {
                       return !used.insert(observation.point).second;
                     }),
      observations.end());
}
void StereoMapFusion::CanonicalizeAll(std::vector<StereoFrame>& frames,
                                      size_t point_count) const {
  std::vector<uint32_t> seen(std::max(parents_.size(), point_count), 0);
  uint32_t generation = 0;
  for (auto& frame : frames) {
    if (++generation == 0) {
      std::fill(seen.begin(), seen.end(), 0);
      generation = 1;
    }
    std::unordered_set<int> out_of_range;
    auto& observations = frame.observations;
    size_t write = 0;
    for (size_t read = 0; read < observations.size(); ++read) {
      Observation observation = observations[read];
      observation.point = Root(observation.point);
      const int point = observation.point;
      if (point >= 0 && static_cast<size_t>(point) < seen.size()) {
        if (seen[point] == generation) continue;
        seen[point] = generation;
      } else if (!out_of_range.insert(point).second) {
        continue;
      }
      observations[write++] = observation;
    }
    observations.resize(write);
  }
}
bool StereoMapFusion::HasAliases() const {
  for (size_t i = 0; i < parents_.size(); ++i)
    if (parents_[i] != static_cast<int>(i)) return true;
  return false;
}
bool StereoMapFusion::ValidMatch(const Observation& match,
                                 size_t point_count) const {
  return match.point >= 0 && static_cast<size_t>(match.point) < point_count &&
         std::isfinite(match.pixel.x) && std::isfinite(match.pixel.y) &&
         std::isfinite(match.right) && match.right >= 0;
}
bool StereoMapFusion::MayMerge(const StereoFrame& frame,
                               const std::vector<Observation>& matches,
                               size_t point_count) const {
  for (size_t i = 0; i < matches.size(); ++i) {
    if (!ValidMatch(matches[i], point_count)) continue;
    const int point = Root(matches[i].point);
    for (const auto& observation : frame.observations) {
      if (Root(observation.point) == point) continue;
      if (cv::norm(observation.pixel - matches[i].pixel) < 2.0) return true;
    }
    for (size_t j = 0; j < i; ++j) {
      if (!ValidMatch(matches[j], point_count)) continue;
      if (Root(matches[j].point) == point) continue;
      if (cv::norm(matches[j].pixel - matches[i].pixel) < 2.0) return true;
    }
  }
  return false;
}
void StereoMapFusion::Synchronize(std::vector<Landmark>& points) const {
  for (size_t i = 0; i < parents_.size(); ++i)
    points.at(i).position = points.at(Root(static_cast<int>(i))).position;
}
MapFusionResult StereoMapFusion::Apply(
    std::vector<StereoFrame>& frames, std::vector<Landmark>& points,
    int current, const std::vector<Observation>& matches, bool fast_path,
    bool targeted_observers,
    const std::vector<std::vector<int>>& archived_points) {
  auto& frame = frames.at(current);
  Resize(points.size());
  MapFusionResult result;
  if (matches.empty()) return result;
  if (fast_path && !MayMerge(frame, matches, points.size())) {
    for (const Observation& match : matches) {
      if (!ValidMatch(match, points.size())) continue;
      Observation accepted = match;
      accepted.point = Root(accepted.point);
      bool present = false;
      for (const auto& observation : frame.observations) {
        if (Root(observation.point) == accepted.point) {
          present = true;
          break;
        }
      }
      if (present) continue;
      frame.observations.push_back(accepted);
      ++result.added;
    }
    for (size_t i = 0; i < parents_.size(); ++i) parents_[i] = Root(i);
    Synchronize(points);
    return result;
  }
  std::vector<std::vector<int>> observers(points.size());
  if (targeted_observers) {
    std::vector<uint8_t> needed(points.size(), 0);
    for (const auto& match : matches) {
      if (!ValidMatch(match, points.size())) continue;
      needed.at(Root(match.point)) = 1;
    }
    for (const auto& observation : frame.observations)
      needed.at(Root(observation.point)) = 1;
    for (size_t i = 0; i < frames.size(); ++i)
      for (const auto& feature : frames[i].observations) {
        const int point = Root(feature.point);
        if (needed.at(point)) observers[point].push_back(static_cast<int>(i));
      }
    for (size_t i = 0; i < observers.size(); ++i) {
      if (!needed[i]) continue;
      auto& observed = observers[i];
      observed.erase(std::unique(observed.begin(), observed.end()),
                     observed.end());
    }
  } else {
    for (size_t i = 0; i < frames.size(); ++i)
      for (const auto& feature : frames[i].observations)
        observers.at(Root(feature.point)).push_back(static_cast<int>(i));
    for (auto& observed : observers) {
      observed.erase(std::unique(observed.begin(), observed.end()),
                     observed.end());
    }
  }
  for (size_t frame_id = 0; frame_id < archived_points.size(); ++frame_id)
    for (const int id : archived_points[frame_id])
      observers.at(Root(id)).push_back(static_cast<int>(frame_id));
  if (!archived_points.empty())
    for (auto& observed : observers) {
      std::sort(observed.begin(), observed.end());
      observed.erase(std::unique(observed.begin(), observed.end()),
                     observed.end());
    }
  for (auto match : matches) {
    if (match.point < 0 || match.point >= static_cast<int>(points.size()) ||
        !std::isfinite(match.pixel.x) || !std::isfinite(match.pixel.y) ||
        !std::isfinite(match.right) || match.right < 0)
      continue;
    match.point = Root(match.point);
    auto closest = frame.observations.end();
    double distance = 2;
    bool present = false;
    for (auto it = frame.observations.begin(); it != frame.observations.end();
         ++it) {
      if (Root(it->point) == match.point) {
        present = true;
        break;
      }
      const double candidate = cv::norm(it->pixel - match.pixel);
      if (candidate < distance) {
        closest = it;
        distance = candidate;
      }
    }
    if (present) continue;
    if (closest != frame.observations.end()) {
      const int other = Root(closest->point);
      if (distance > 1.5 || closest->right < 0 ||
          std::abs(closest->right - match.right) > 1.5) {
        ++result.conflicts;
        continue;
      }
      // Two distinct features seen in one image cannot be the same landmark.
      std::vector<int> common;
      std::set_intersection(observers[match.point].begin(),
                            observers[match.point].end(),
                            observers[other].begin(), observers[other].end(),
                            std::back_inserter(common));
      if (!common.empty()) {
        ++result.conflicts;
        continue;
      }
      const int keep = std::min(match.point, other);
      const int retire = std::max(match.point, other);
      std::vector<int> combined;
      std::set_union(observers[keep].begin(), observers[keep].end(),
                     observers[retire].begin(), observers[retire].end(),
                     std::back_inserter(combined));
      observers[keep] = std::move(combined);
      observers[retire].clear();
      parents_[retire] = keep;
      match.point = keep;
      *closest = match;
      ++result.merged;
    } else {
      frame.observations.push_back(match);
      auto& observed = observers[match.point];
      observed.insert(
          std::lower_bound(observed.begin(), observed.end(), current), current);
      ++result.added;
    }
  }
  for (size_t i = 0; i < parents_.size(); ++i) parents_[i] = Root(i);
  if (result.merged)
    for (auto& historical : frames) Canonicalize(historical);
  Synchronize(points);
  return result;
}
}  // namespace keyframe
