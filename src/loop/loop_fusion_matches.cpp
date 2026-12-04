#include "extras/vslam_keyframe_localization/loop_fusion_matches.h"

#include <cmath>
#include <stdexcept>
#include <unordered_set>

#include "extras/vslam_keyframe_localization/stereo_factor_factory.h"

namespace keyframe {
namespace {
bool ValidFrameIds(const std::vector<StereoFrame>& frames) {
  for (size_t i = 0; i < frames.size(); ++i)
    if (frames[i].id != static_cast<int>(i)) return false;
  return true;
}

void ValidateGeometry(const LoopGeometryResult& geometry, int current,
                      const std::vector<StereoFrame>& frames,
                      const std::vector<Landmark>& points,
                      const StereoMapFusion& fusion) {
  if (!geometry.accepted || geometry.reference < 0 ||
      geometry.current != current || geometry.reference == current ||
      !ValidFrameIds(frames) || current < 0 ||
      static_cast<size_t>(current) >= frames.size() ||
      static_cast<size_t>(geometry.reference) >= frames.size() ||
      !frames[current].keyframe || !frames[geometry.reference].keyframe ||
      geometry.matches < geometry.inliers || geometry.inliers < 0 ||
      geometry.pairs.size() != static_cast<size_t>(geometry.inliers))
    throw std::invalid_argument("Invalid accepted loop geometry endpoints");
  if (!geometry.current_from_reference.translation.allFinite() ||
      !geometry.current_from_reference.rotation.allFinite())
    throw std::invalid_argument("Loop geometry pose is nonfinite");
  for (const auto& frame : frames)
    for (const auto& observation : frame.observations)
      if (observation.point < 0 ||
          static_cast<size_t>(observation.point) >= points.size() ||
          !std::isfinite(observation.pixel.x) ||
          !std::isfinite(observation.pixel.y) ||
          !std::isfinite(observation.right))
        throw std::invalid_argument("Loop frame contains an invalid map ID");

  std::unordered_set<int> reference_features, current_features;
  std::unordered_set<int> reference_points, current_points;
  for (const auto& pair : geometry.pairs) {
    if (pair.reference_feature < 0 || pair.current_feature < 0 ||
        !reference_features.insert(pair.reference_feature).second ||
        !current_features.insert(pair.current_feature).second)
      throw std::invalid_argument("Loop feature pairs must be one-to-one");
    if (pair.reference_point < -1 || pair.current_point < -1 ||
        (pair.reference_point >= 0 &&
         static_cast<size_t>(pair.reference_point) >= points.size()) ||
        (pair.current_point >= 0 &&
         static_cast<size_t>(pair.current_point) >= points.size()))
      throw std::invalid_argument("Loop pair contains an invalid map ID");
    if (pair.reference_point >= 0 &&
        !reference_points.insert(fusion.Representative(pair.reference_point))
             .second)
      throw std::invalid_argument("Loop reference map IDs are not unique");
    if (pair.current_point >= 0 &&
        !current_points.insert(fusion.Representative(pair.current_point))
             .second)
      throw std::invalid_argument("Loop current map IDs are not unique");
  }
}

const Observation* FindObservation(const StereoFrame& frame,
                                   const StereoMapFusion& fusion,
                                   int representative) {
  const Observation* found = nullptr;
  for (const auto& observation : frame.observations)
    if (fusion.Representative(observation.point) == representative) {
      if (found) return nullptr;
      found = &observation;
    }
  return found;
}

std::vector<Observation> VerifiedFusionMatches(
    const LoopGeometryResult& geometry, const std::vector<StereoFrame>& frames,
    const std::vector<Landmark>& points, const StereoMapFusion& fusion,
    const StereoFactorFactory* reprojection) {
  std::vector<Observation> matches;
  const auto& reference = frames[geometry.reference];
  const auto& current = frames[geometry.current];
  for (const auto& pair : geometry.pairs) {
    if (pair.reference_point < 0 || pair.current_point < 0) continue;
    const int reference_id = fusion.Representative(pair.reference_point);
    const int current_id = fusion.Representative(pair.current_point);
    if (reference_id == current_id) continue;
    const auto* reference_observation =
        FindObservation(reference, fusion, reference_id);
    const auto* paired_observation =
        FindObservation(current, fusion, current_id);
    if (!reference_observation || !paired_observation) continue;
    if (reprojection &&
        (reference_observation->right < 0 ||
         !reprojection->Inlier(reference.pose, *reference_observation,
                               points[current_id], 2.) ||
         !reprojection->Inlier(current.pose, *paired_observation,
                               points[reference_id], 2.)))
      continue;

    const Observation* nearest = nullptr;
    double distance = 2.0;
    for (const auto& observation : current.observations) {
      const double candidate =
          cv::norm(observation.pixel - paired_observation->pixel);
      if (candidate < distance) {
        distance = candidate;
        nearest = &observation;
      }
    }
    if (nearest != paired_observation || distance > 1.5 ||
        paired_observation->right < 0)
      continue;
    Observation match = *paired_observation;
    match.point = reference_id;
    matches.push_back(match);
  }
  return matches;
}
}  // namespace

std::vector<Observation> PrepareLoopFusionMatches(
    const LoopGeometryResult& geometry, const std::vector<StereoFrame>& frames,
    const std::vector<Landmark>& points, const StereoMapFusion& fusion,
    const StereoFactorFactory* reprojection) {
  ValidateGeometry(geometry, geometry.current, frames, points, fusion);
  return VerifiedFusionMatches(geometry, frames, points, fusion, reprojection);
}

}  // namespace keyframe
