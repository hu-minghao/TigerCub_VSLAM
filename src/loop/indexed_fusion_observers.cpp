#include <algorithm>
#include <stdexcept>

#include "extras/vslam_keyframe_localization/indexed_fusion_internal.h"

namespace keyframe {
IndexedObserverState::IndexedObserverState(
    const FusionObservationLookup& callbacks, ObservationFrameInfo target,
    uint64_t through_seq)
    : lookup(callbacks),
      session(target.session),
      commit_seq(through_seq),
      target_id(target.frame_id) {
  const ObservationFrameInfo actual = FrameInfo(target_id);
  if (actual.session != target.session || actual.frame_id != target.frame_id ||
      actual.keyframe != target.keyframe ||
      actual.last_seq != target.last_seq ||
      actual.revision != target.revision) {
    throw std::invalid_argument("target frame metadata changed during lookup");
  }
}

ObservationFrameInfo IndexedObserverState::FrameInfo(int frame_id) {
  const auto cached = metadata.find(frame_id);
  if (cached != metadata.end()) return cached->second;
  const ObservationFrameInfo info = lookup.frame_info(frame_id);
  if (info.frame_id != frame_id || info.session != session ||
      info.session == 0 || info.last_seq == 0 || info.revision == 0 ||
      info.last_seq > commit_seq) {
    throw std::invalid_argument("observer frame metadata is invalid");
  }
  return metadata.emplace(frame_id, info).first->second;
}

const std::vector<int>& IndexedObserverState::NonTargetObservers(
    int representative, AliasBuilder& aliases) {
  const auto cached_class = class_observers.find(representative);
  if (cached_class != class_observers.end()) return cached_class->second;

  std::vector<int> result;
  for (int raw_point : aliases.Members(representative)) {
    auto found = raw_observers.find(raw_point);
    if (found == raw_observers.end()) {
      std::vector<int> observers = lookup.raw_observers(raw_point);
      if (!std::is_sorted(observers.begin(), observers.end()) ||
          std::adjacent_find(observers.begin(), observers.end()) !=
              observers.end() ||
          std::any_of(observers.begin(), observers.end(),
                      [](int id) { return id < 0; })) {
        throw std::invalid_argument("observer posting list is invalid");
      }
      found = raw_observers.emplace(raw_point, std::move(observers)).first;
    }
    std::vector<int> validated;
    validated.reserve(found->second.size());
    for (int frame_id : found->second) {
      FrameInfo(frame_id);
      if (frame_id != target_id) validated.push_back(frame_id);
    }
    std::vector<int> combined;
    combined.reserve(result.size() + validated.size());
    std::set_union(result.begin(), result.end(), validated.begin(),
                   validated.end(), std::back_inserter(combined));
    result = std::move(combined);
  }
  return class_observers.emplace(representative, std::move(result))
      .first->second;
}

void IndexedObserverState::MergeClasses(int keep, int retire) {
  auto kept = class_observers.find(keep);
  auto retired = class_observers.find(retire);
  if (kept == class_observers.end() || retired == class_observers.end())
    throw std::logic_error("union observer classes were not staged");
  std::vector<int> combined;
  combined.reserve(kept->second.size() + retired->second.size());
  std::set_union(kept->second.begin(), kept->second.end(),
                 retired->second.begin(), retired->second.end(),
                 std::back_inserter(combined));
  kept->second = std::move(combined);
  class_observers.erase(retired);
}
}  // namespace keyframe
