#include "extras/vslam_keyframe_localization/keyframe_policy.h"

#include <algorithm>
#include <cmath>
#include <unordered_map>

#include "extras/vslam_keyframe_localization/stereo_model_context.h"

namespace keyframe {
namespace {
double MedianDisplacement(const StereoFrame& frame, const StereoFrame& last) {
  std::unordered_map<int, cv::Point2f> previous;
  for (const auto& observation : last.observations)
    if (observation.point >= 0)
      previous.emplace(observation.point, observation.pixel);
  std::vector<double> distances;
  for (const auto& observation : frame.observations) {
    if (observation.point < 0) continue;
    const auto found = previous.find(observation.point);
    if (found == previous.end()) continue;
    const double distance = cv::norm(observation.pixel - found->second);
    if (std::isfinite(distance)) distances.push_back(distance);
  }
  if (distances.empty()) return 0;
  std::sort(distances.begin(), distances.end());
  const size_t middle = distances.size() / 2;
  return distances.size() % 2
             ? distances[middle]
             : .5 * (distances[middle - 1] + distances[middle]);
}
}  // namespace
KeyframePolicy::KeyframePolicy(
    Camera camera, std::shared_ptr<const StereoModelContext> context,
    int feature_target)
    : near_counter_(camera, context),
      raw_(static_cast<bool>(context)),
      near_depth_(35 * (context ? context->rig().baseline() : camera.baseline)),
      minimum_tracked_(std::clamp<int64_t>(2LL * feature_target / 3, 50, 250)) {
}

size_t KeyframePolicy::CountNear(
    const std::vector<Observation>& observations) const {
  return near_counter_.CountNear(observations);
}
size_t KeyframePolicy::CountNear(const std::vector<StereoSeed>& seeds) const {
  size_t count = 0;
  for (const auto& seed : seeds) {
    if (!seed.position.allFinite()) continue;
    const double depth = raw_ ? seed.position.norm() : seed.position.z();
    if (depth > 0 && depth < near_depth_ - (raw_ ? 1e-6 : 0)) ++count;
  }
  return count;
}
bool KeyframePolicy::NeedsNearProbe(const TrackingResult& result,
                                    const StereoFrame* last,
                                    const KeyframeDemand& demand,
                                    int feature_target) const {
  const int maximum_new = std::max(
      0, feature_target - static_cast<int>(result.frame.observations.size()));
  return result.state != TrackingState::kLost && result.pose_valid && last &&
         !demand.requested &&
         StereoKeyframeInserter::ShouldInsert(demand.tracked_near, maximum_new);
}
void KeyframePolicy::AddNearSupply(KeyframeDemand& demand,
                                   const std::vector<StereoSeed>& seeds) const {
  demand.added_near = CountNear(seeds);
  if (StereoKeyframeInserter::ShouldInsert(demand.tracked_near,
                                           demand.added_near)) {
    demand.requested = true;
    demand.reasons |= static_cast<uint32_t>(KeyframeReason::kNearSupply);
  }
}
KeyframeDemand KeyframePolicy::Evaluate(
    const TrackingResult& result, const StereoFrame* last, int gap,
    const std::vector<StereoSeed>& seeds, bool seed_probe,
    const BackendResources& resources) const {
  // Busy optimization and mapper admission do not change frontend evidence.
  (void)resources;
  KeyframeDemand demand;
  if (result.state == TrackingState::kLost) return demand;
  const bool initial = !last;
  if (!result.pose_valid &&
      !(initial && result.state == TrackingState::kInitializing))
    return demand;
  auto add = [&](KeyframeReason reason, bool urgent = false) {
    demand.requested = true;
    demand.urgent = demand.urgent || urgent;
    demand.reasons |= static_cast<uint32_t>(reason);
  };
  demand.tracked_near = CountNear(result.frame.observations);
  if (initial) add(KeyframeReason::kInitial, true);
  if (result.frame.observations.size() < static_cast<size_t>(minimum_tracked_))
    add(KeyframeReason::kLowSupport, true);
  if (result.state == TrackingState::kDegraded)
    add(KeyframeReason::kDegraded, true);
  if (result.relocalized) add(KeyframeReason::kRelocalized, true);
  if (last) {
    const int64_t distance = static_cast<int64_t>(result.frame.id) - last->id;
    if (distance >= gap) add(KeyframeReason::kFrameGap);
    demand.translation =
        (result.frame.pose.Center() - last->pose.Center()).norm();
    demand.rotation = Eigen::AngleAxisd(result.frame.pose.rotation *
                                        last->pose.rotation.transpose())
                          .angle();
    demand.parallax = MedianDisplacement(result.frame, *last);
    demand.elapsed_seconds =
        static_cast<double>((static_cast<long double>(result.frame.timestamp) -
                             static_cast<long double>(last->timestamp)) *
                            1e-9L);
    if (distance >= 2) {
      if (demand.translation >= .15 || demand.rotation >= .12)
        add(KeyframeReason::kMotion);
      if (demand.parallax >= 12) add(KeyframeReason::kParallax);
      if (demand.elapsed_seconds >= .5) add(KeyframeReason::kElapsed);
      if (result.quality.occupied_cells < 4) add(KeyframeReason::kLowCoverage);
      if (result.quality.stereo_observations < 80)
        add(KeyframeReason::kLowStereo);
    }
  }
  if (seed_probe) AddNearSupply(demand, seeds);
  return demand;
}
}  // namespace keyframe
