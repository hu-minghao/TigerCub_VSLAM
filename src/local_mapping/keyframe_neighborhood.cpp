#include "extras/vslam_keyframe_localization/keyframe_neighborhood.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <unordered_set>

namespace keyframe {
namespace {
struct Score {
  std::unordered_set<int> shared;
  size_t valid_rays = 0;
  double baseline_sum = 0;
  double Baseline() const { return valid_rays ? baseline_sum / valid_rays : 0; }
};

void AddBaseline(const NeighborhoodReference& reference,
                 const CameraPose& candidate, Score& score) {
  Vector3 history_ray = reference.position - candidate.Center();
  Vector3 active_ray = reference.position - reference.center;
  const double history_norm = history_ray.stableNorm();
  const double active_norm = active_ray.stableNorm();
  if (!history_ray.allFinite() || !active_ray.allFinite() ||
      !std::isfinite(history_norm) || !std::isfinite(active_norm) ||
      history_norm <= 0 || active_norm <= 0)
    return;
  history_ray /= history_norm;
  active_ray /= active_norm;
  const double baseline = history_ray.cross(active_ray).squaredNorm();
  if (!std::isfinite(baseline)) return;
  score.baseline_sum += baseline;
  ++score.valid_rays;
}
}  // namespace

KeyframeNeighborhood RankKeyframeNeighborhood(
    const std::vector<const StereoFrame*>& chronological, size_t scan_limit,
    LocalBaNeighborhood mode,
    const std::function<std::optional<NeighborhoodReference>(int)>& reference,
    bool require_shared) {
  if (!reference || (mode != LocalBaNeighborhood::kTemporal &&
                     mode != LocalBaNeighborhood::kCovisibility))
    throw std::invalid_argument("Invalid keyframe neighborhood query");
  for (const auto* frame : chronological)
    if (!frame) throw std::invalid_argument("Missing neighborhood frame");

  KeyframeNeighborhood result;
  std::vector<Score> scores(chronological.size());
  std::vector<size_t> cursors(chronological.size());
  bool remaining = true;
  while (remaining && result.scanned_observations < scan_limit) {
    remaining = false;
    for (size_t rev = chronological.size();
         rev > 0 && result.scanned_observations < scan_limit;) {
      const size_t i = --rev;
      const auto& frame = *chronological[i];
      if (cursors[i] == frame.observations.size()) continue;
      remaining = true;
      const auto& observation = frame.observations[cursors[i]++];
      ++result.scanned_observations;
      const auto view = reference(observation.point);
      if (!view || !scores[i].shared.insert(view->point).second) continue;
      if (mode == LocalBaNeighborhood::kCovisibility)
        AddBaseline(*view, frame.pose, scores[i]);
    }
  }

  std::vector<size_t> ranked;
  ranked.reserve(chronological.size());
  for (size_t i = 0; i < chronological.size(); ++i) {
    result.scan_truncated |= cursors[i] < chronological[i]->observations.size();
    if (!require_shared || !scores[i].shared.empty()) ranked.push_back(i);
  }
  std::sort(ranked.begin(), ranked.end(), [&](size_t a, size_t b) {
    if (mode == LocalBaNeighborhood::kCovisibility) {
      if (scores[a].shared.size() != scores[b].shared.size())
        return scores[a].shared.size() > scores[b].shared.size();
      if (scores[a].Baseline() != scores[b].Baseline())
        return scores[a].Baseline() > scores[b].Baseline();
    }
    return a > b;
  });
  result.ranked_ids.reserve(ranked.size());
  for (size_t i : ranked) result.ranked_ids.push_back(chronological[i]->id);
  return result;
}
}  // namespace keyframe
