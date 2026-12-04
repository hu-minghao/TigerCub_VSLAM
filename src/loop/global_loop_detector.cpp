#include "extras/vslam_keyframe_localization/global_loop_detector.h"

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <stdexcept>
#include <unordered_set>

namespace keyframe {
namespace {
constexpr int kMaximumGroupOrdinalDistance = 6;
constexpr int kRequiredConsecutiveHits = 3;
constexpr int kAcceptedCooldownKeyframes = 10;
constexpr size_t kRecentOrdinalWindow = 50;
constexpr size_t kStrongCovisibilityPoints = 30;

bool GroupsIntersect(const LoopPlace& first, const LoopPlace& second) {
  return std::abs(first.ordinal - second.ordinal) <=
         kMaximumGroupOrdinalDistance;
}

bool CandidateGroupsIntersect(const LoopPlace& place,
                              const std::vector<LoopPlace>& group) {
  return std::any_of(group.begin(), group.end(), [&](const LoopPlace& member) {
    return GroupsIntersect(place, member);
  });
}

}  // namespace

GlobalLoopDetector::GlobalLoopDetector(
    const Camera& camera, const std::filesystem::path& vocabulary_path,
    FeatureParallelExecutor* parallel, int loop_features,
    std::shared_ptr<const StereoModelContext> raw)
    : camera_(camera),
      vocabulary_(vocabulary_path),
      parallel_(parallel),
      loop_features_(loop_features),
      raw_(std::move(raw)) {}

std::vector<LoopPlace> GlobalLoopDetector::QueryAndRemember(
    const StereoImages& images, const StereoFrame& frame, int ordinal,
    int query_stride, LoopQueryTiming* timing) {
  if (features_.find(frame.id) != features_.end()) {
    throw std::invalid_argument("A keyframe can only be remembered once");
  }

  using Clock = std::chrono::steady_clock;
  const auto started = Clock::now();
  const auto elapsed = [](auto from, auto to) {
    return std::chrono::duration<double, std::milli>(to - from).count();
  };
  LoopFeatures extracted = ExtractLoopFeatures(camera_, images, frame, ordinal,
                                               parallel_, loop_features_, raw_);
  const auto features_done = Clock::now();
  const LoopWords words = vocabulary_.Transform(extracted.descriptors);
  const auto vocabulary_done = Clock::now();
  std::vector<LoopPlace> queried =
      index_.Query(words, frame.timestamp, 10, ordinal, kRecentOrdinalWindow);
  std::unordered_set<int> current_points;
  for (const auto& observation : extracted.observations)
    if (observation.point >= 0) current_points.insert(observation.point);
  queried.erase(std::remove_if(queried.begin(), queried.end(),
                               [&](const LoopPlace& place) {
                                 const auto found = features_.find(place.frame);
                                 if (found == features_.end()) return false;
                                 size_t shared = 0;
                                 for (const auto& observation :
                                      found->second.observations)
                                   if (observation.point >= 0 &&
                                       current_points.count(observation.point))
                                     ++shared;
                                 return shared >= kStrongCovisibilityPoints;
                               }),
                queried.end());

  const bool consecutive = previous_query_ordinal_ >= 0 &&
                           ordinal > previous_query_ordinal_ &&
                           ordinal - previous_query_ordinal_ == query_stride;
  if (!consecutive) {
    consecutive_hits_ = 0;
    previous_group_.clear();
  }

  std::vector<LoopPlace> current_group;
  if (consecutive_hits_ == 0) {
    current_group = queried;
    consecutive_hits_ = queried.empty() ? 0 : 1;
  } else {
    for (const LoopPlace& place : queried) {
      if (CandidateGroupsIntersect(place, previous_group_)) {
        current_group.push_back(place);
      }
    }
    consecutive_hits_ = current_group.empty() ? 0 : consecutive_hits_ + 1;
    if (current_group.empty() && !queried.empty()) {
      current_group = queried;
      consecutive_hits_ = 1;
    }
  }

  previous_group_ = current_group;
  previous_query_ordinal_ = ordinal;
  index_.Insert(frame.id, ordinal, frame.timestamp, words);
  features_.emplace(frame.id, std::move(extracted));
  if (timing) {
    timing->features_ms = elapsed(started, features_done);
    timing->vocabulary_ms = elapsed(features_done, vocabulary_done);
    timing->index_ms = elapsed(vocabulary_done, Clock::now());
  }

  const bool cooling_down =
      last_accepted_ordinal_ >= 0 &&
      ordinal - last_accepted_ordinal_ < kAcceptedCooldownKeyframes;
  if (cooling_down) return {};
  if (consecutive_hits_ < kRequiredConsecutiveHits) return {};
  return current_group;
}

const LoopFeatures& GlobalLoopDetector::Features(int frame) const {
  const auto found = features_.find(frame);
  if (found == features_.end()) {
    throw std::out_of_range("Loop features are unavailable for the frame");
  }
  return found->second;
}

void GlobalLoopDetector::Clear() {
  index_.Clear();
  features_.clear();
  previous_group_.clear();
  consecutive_hits_ = 0;
  previous_query_ordinal_ = -1;
  last_accepted_ordinal_ = -1;
}

void GlobalLoopDetector::Accepted(int ordinal) {
  last_accepted_ordinal_ = ordinal;
  consecutive_hits_ = 0;
  previous_group_.clear();
  previous_query_ordinal_ = ordinal;
}

}  // namespace keyframe
