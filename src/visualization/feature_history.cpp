#include "tiger_vslam/feature_history.h"

#include <unordered_set>
#include <utility>

namespace keyframe {
std::vector<RuntimeFeature> FeatureHistory::Update(
    const StereoFrame& frame, const FrameDiagnostics& diagnostics) {
  std::unordered_set<int> active;
  std::vector<RuntimeFeature> result;
  for (const auto& o : frame.observations) {
    active.insert(o.point);
    auto& track = tracks_[o.point];
    const bool same = track.frame == frame.id;
    const bool continuous = track.frame == frame.id - 1 || same;
    if (!continuous || track.tail.empty()) {
      track.first = frame.timestamp;
      track.tail.clear();
    }
    if (!same)
      track.tail.push_back(o.pixel);
    else if (!track.tail.empty())
      track.tail.back() = o.pixel;
    track.frame = frame.id;
    while (track.tail.size() > 10) track.tail.pop_front();
    RuntimeFeature feature;
    feature.id = o.point;
    feature.pixel = o.pixel;
    feature.right = {o.right, o.right_y};
    feature.stereo = o.right >= 0 && o.right_y >= 0;
    feature.age_seconds = (frame.timestamp - track.first) * 1e-9;
    feature.state = continuous && track.tail.size() > 1 ? FeatureState::kTracked
                                                        : FeatureState::kNew;
    feature.tail.assign(track.tail.begin(), track.tail.end());
    result.push_back(std::move(feature));
  }
  std::unordered_set<int> candidates;
  for (const auto& o : diagnostics.candidates) {
    candidates.insert(o.point);
    if (active.count(o.point)) continue;
    RuntimeFeature f;
    f.id = o.point;
    f.pixel = o.pixel;
    f.state = FeatureState::kRejected;
    if (tracks_.count(o.point))
      f.age_seconds = (frame.timestamp - tracks_.at(o.point).first) * 1e-9;
    result.push_back(f);
  }
  for (auto it = tracks_.begin(); it != tracks_.end();) {
    if (active.count(it->first)) {
      ++it;
      continue;
    }
    // Failed temporal LK has no valid current location: mark its last location.
    if (!candidates.count(it->first) && !it->second.tail.empty()) {
      RuntimeFeature f;
      f.id = it->first;
      f.pixel = it->second.tail.back();
      f.state = FeatureState::kLost;
      f.age_seconds = (frame.timestamp - it->second.first) * 1e-9;
      result.push_back(f);
    }
    it = tracks_.erase(it);
  }
  return result;
}
}  // namespace keyframe
