#include <algorithm>
#include <iterator>
#include <limits>
#include <stdexcept>
#include <utility>

#include "extras/vslam_keyframe_localization/observation_store_internal.h"

namespace keyframe {
void ObservationWriteState::Stage(ObservationOverlay& overlay,
                                  std::vector<FrozenObservationFrame>& frames) {
  const auto& o = *overlay.impl_;
  frame_count = frames.size();
  old_raw.reserve(frames.size());
  new_raw.reserve(frames.size());
  // Each changed membership stages the shared point's final vector once. All
  // frame replacements contribute to that same vector, preserving other frames.
  auto change = [&](int point, int frame, bool add) {
    auto staged = posting_updates.find(point);
    if (staged == posting_updates.end()) {
      auto old = o.postings.find(point);
      staged = posting_updates
                   .emplace(point, old == o.postings.end() ? std::vector<int>{}
                                                           : old->second)
                   .first;
      if (old != o.postings.end())
        retired_postings.emplace(point, std::vector<int>{});
    }
    auto& members = staged->second;
    auto pos = std::lower_bound(members.begin(), members.end(), frame);
    if (add) {
      if (pos != members.end() && *pos == frame)
        throw std::logic_error("Duplicate posting membership");
      members.insert(pos, frame);
    } else {
      if (pos == members.end() || *pos != frame)
        throw std::logic_error("Missing posting membership");
      members.erase(pos);
    }
  };
  for (auto& frame : frames) {
    const auto info = frame.info();
    if (info.session != o.session)
      throw std::invalid_argument("Observation batch metadata mismatch");
    const auto old = o.frames.find(info.frame_id);
    if (old != o.frames.end()) {
      auto previous = old->second->info();
      if (previous.keyframe != info.keyframe ||
          info.revision <= previous.revision ||
          info.last_seq < previous.last_seq)
        throw std::invalid_argument("Observation batch replacement is stale");
    }
    auto next =
        std::make_shared<const FrozenObservationFrame>(std::move(frame));
    if (!raw.emplace(info.frame_id, next).second)
      throw std::invalid_argument("Duplicate observation batch ID");
    new_raw.push_back(next);
    const std::vector<int> empty;
    const auto& previous =
        old == o.frames.end() ? empty : old->second->point_ids_;
    const auto& points = next->point_ids_;
    auto before = previous.begin();
    auto after = points.begin();
    while (before != previous.end() && after != points.end()) {
      if (*before < *after) {
        change(*before++, info.frame_id, false);
      } else if (*after < *before) {
        change(*after++, info.frame_id, true);
      } else {
        ++before;
        ++after;
      }
    }
    while (before != previous.end()) change(*before++, info.frame_id, false);
    while (after != points.end()) change(*after++, info.frame_id, true);
    if (old != o.frames.end()) old_raw.push_back(old->second);
  }
  posting_entries = o.posting_entries;
  for (const auto& entry : retired_postings)
    posting_entries -= o.postings.at(entry.first).size();
  for (const auto& entry : posting_updates) {
    if (entry.second.size() >
        std::numeric_limits<size_t>::max() - posting_entries)
      throw std::overflow_error("Observation posting count overflow");
    posting_entries += entry.second.size();
  }
  for (auto it = posting_updates.begin(); it != posting_updates.end();) {
    if (o.postings.find(it->first) == o.postings.end()) {
      auto next = std::next(it);
      new_postings.insert(posting_updates.extract(it));
      it = next;
    } else
      ++it;
  }
}
void ObservationWriteState::Install(ObservationOverlay& overlay) noexcept {
  auto& o = *overlay.impl_;
  for (auto it = raw.begin(); it != raw.end();) {
    auto current = o.frames.find(it->first);
    if (current == o.frames.end()) {
      auto next = std::next(it);
      o.frames.insert(raw.extract(it));
      it = next;
    } else {
      current->second.swap(it->second);
      ++it;
    }
  }
  for (auto& entry : posting_updates) {
    auto current = o.postings.find(entry.first);
    // These preallocated empty retirement slots receive the exact old buffer.
    current->second.swap(retired_postings.find(entry.first)->second);
    if (entry.second.empty()) {
      o.postings.erase(current);
    } else {
      current->second.swap(entry.second);
    }
  }
  while (!new_postings.empty())
    o.postings.insert(new_postings.extract(new_postings.begin()));
  if (frame_count) {
    o.posting_entries = posting_entries;
    ++o.generation;
  }
}
}  // namespace keyframe
