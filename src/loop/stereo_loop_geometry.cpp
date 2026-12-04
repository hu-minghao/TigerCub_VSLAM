#include "extras/vslam_keyframe_localization/stereo_loop_geometry.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <opencv2/calib3d.hpp>
#include <opencv2/features2d.hpp>
#include <stdexcept>
#include <unordered_set>
#include <utility>

#include "extras/vslam_keyframe_localization/feature_parallel.h"
#include "extras/vslam_keyframe_localization/stereo_loop_geometry_refinement.h"
#include "extras/vslam_keyframe_localization/stereo_model_context.h"

namespace keyframe {
namespace {
constexpr int kMinimumInliers = 40;
constexpr double kRatioThreshold = 0.75;
constexpr double kMaximumDescriptorDistance = 60.0;
constexpr double kRansacReprojectionThreshold = 1.5;
constexpr double kMaximumReprojectionError = 2.5;
constexpr double kMaximumMedianReprojectionError = 0.8;
constexpr double kMaximumPoseTranslationError = 0.06;
constexpr double kMaximumPoseRotationError = 0.015;

class RngScope {
 public:
  RngScope() : state_(cv::theRNG().state) { cv::theRNG().state = 0x4c4f4f50; }
  ~RngScope() { cv::theRNG().state = state_; }
  RngScope(const RngScope&) = delete;
  RngScope& operator=(const RngScope&) = delete;

 private:
  uint64_t state_;
};

bool ValidFeatures(const LoopFeatures& features) {
  const size_t count = features.keypoints.size();
  if (features.frame < 0 || features.image_size.width <= 0 ||
      features.image_size.height <= 0 || features.descriptors.empty() ||
      features.descriptors.type() != CV_8UC1 ||
      features.descriptors.cols != 32 ||
      features.descriptors.rows != static_cast<int>(count) ||
      features.observations.size() != count ||
      features.camera_points.size() != count ||
      features.depth_valid.size() != count)
    return false;
  for (size_t i = 0; i < count; ++i) {
    if (!std::isfinite(features.keypoints[i].pt.x) ||
        !std::isfinite(features.keypoints[i].pt.y) ||
        !std::isfinite(features.observations[i].pixel.x) ||
        !std::isfinite(features.observations[i].pixel.y) ||
        !std::isfinite(features.observations[i].right) ||
        !std::isfinite(features.observations[i].right_y) ||
        features.observations[i].pixel.x < 0 ||
        features.observations[i].pixel.y < 0 ||
        features.observations[i].pixel.x >= features.image_size.width ||
        features.observations[i].pixel.y >= features.image_size.height)
      return false;
  }
  return true;
}

bool ValidStereoMeasurements(const LoopFeatures& features, bool raw) {
  for (size_t i = 0; i < features.keypoints.size(); ++i) {
    if (!features.depth_valid[i]) continue;
    const Vector3& point = features.camera_points[i];
    const Observation& observation = features.observations[i];
    if (!point.allFinite() || (!raw && point.z() <= 0) ||
        observation.right < 0 ||
        observation.right >= features.image_size.width ||
        observation.right_y < 0 ||
        observation.right_y >= features.image_size.height)
      return false;
  }
  return true;
}

struct Match {
  int reference = -1;
  int current = -1;
  int reference_point = -1;
  int current_point = -1;
};

bool IdAvailable(int point, int feature, const StereoMapFusion& fusion,
                 const std::unordered_set<int>& mapped,
                 const std::unordered_set<int>& unmapped) {
  return point < 0 ? unmapped.count(feature) == 0
                   : mapped.count(fusion.Representative(point)) == 0;
}

void InsertId(int point, int feature, const StereoMapFusion& fusion,
              std::unordered_set<int>& mapped,
              std::unordered_set<int>& unmapped) {
  if (point < 0)
    unmapped.insert(feature);
  else
    mapped.insert(fusion.Representative(point));
}

std::vector<Match> MatchDescriptors(const LoopFeatures& reference,
                                    const LoopFeatures& current,
                                    const StereoMapFusion& fusion,
                                    FeatureParallelExecutor* parallel) {
  std::vector<std::vector<cv::DMatch>> forward, reverse;
  auto match = [&](size_t begin, size_t end) {
    for (size_t index = begin; index < end; ++index) {
      cv::BFMatcher matcher(cv::NORM_HAMMING, false);
      if (index == 0)
        matcher.knnMatch(reference.descriptors, current.descriptors, forward,
                         2);
      else
        matcher.knnMatch(current.descriptors, reference.descriptors, reverse,
                         2);
    }
  };
  if (parallel)
    parallel->Run(2, match);
  else
    match(0, 2);
  std::vector<int> reverse_best(current.keypoints.size(), -1);
  for (const auto& pair : reverse) {
    if (pair.size() >= 2 &&
        pair[0].distance < kRatioThreshold * pair[1].distance &&
        pair[0].distance <= kMaximumDescriptorDistance)
      reverse_best[pair[0].queryIdx] = pair[0].trainIdx;
  }

  std::vector<Match> matches;
  std::unordered_set<int> used_reference_ids, used_current_ids;
  std::unordered_set<int> used_reference_features, used_current_features;
  for (const auto& pair : forward) {
    if (pair.size() < 2 ||
        !(pair[0].distance < kRatioThreshold * pair[1].distance) ||
        pair[0].distance > kMaximumDescriptorDistance)
      continue;
    const cv::DMatch& best = pair[0];
    if (reverse_best[best.trainIdx] != best.queryIdx) continue;
    const int reference_point = reference.observations[best.queryIdx].point;
    const int current_point = current.observations[best.trainIdx].point;
    if (!IdAvailable(reference_point, best.queryIdx, fusion, used_reference_ids,
                     used_reference_features) ||
        !IdAvailable(current_point, best.trainIdx, fusion, used_current_ids,
                     used_current_features))
      continue;
    InsertId(reference_point, best.queryIdx, fusion, used_reference_ids,
             used_reference_features);
    InsertId(current_point, best.trainIdx, fusion, used_current_ids,
             used_current_features);
    matches.push_back(
        {best.queryIdx, best.trainIdx, reference_point, current_point});
  }
  return matches;
}

CameraPose PoseFromPnP(const std::vector<cv::Point3d>& points,
                       const std::vector<cv::Point2d>& pixels,
                       const Camera& camera, std::vector<int>& inliers) {
  cv::Mat rotation_vector, translation, inlier_rows;
  if (!cv::solvePnPRansac(points, pixels, camera.Matrix(), cv::Mat(),
                          rotation_vector, translation, false, 200,
                          kRansacReprojectionThreshold, .999, inlier_rows,
                          cv::SOLVEPNP_EPNP))
    return {};
  cv::Mat rotation;
  cv::Rodrigues(rotation_vector, rotation);
  CameraPose pose;
  for (int r = 0; r < 3; ++r) {
    pose.translation[r] = translation.at<double>(r);
    for (int c = 0; c < 3; ++c) pose.rotation(r, c) = rotation.at<double>(r, c);
  }
  inliers.reserve(inlier_rows.rows);
  for (int i = 0; i < inlier_rows.rows; ++i)
    inliers.push_back(inlier_rows.at<int>(i));
  return pose;
}

CameraPose EstimatePnP(const Camera& camera, const LoopFeatures& source,
                       const LoopFeatures& target,
                       const std::vector<Match>& matches, bool forward,
                       std::vector<int>& inlier_matches,
                       const StereoModelContext* raw) {
  std::vector<cv::Point3d> object_points;
  std::vector<cv::Point2d> image_points;
  std::vector<int> correspondence;
  for (size_t i = 0; i < matches.size(); ++i) {
    const Match& match = matches[i];
    const int source_index = forward ? match.reference : match.current;
    const int target_index = forward ? match.current : match.reference;
    if (!source.depth_valid[source_index] || !target.depth_valid[target_index])
      continue;
    const Vector3& point = source.camera_points[source_index];
    if (!point.allFinite() || (!raw && point.z() <= 0)) continue;
    const auto pixel = target.observations[target_index].pixel;
    cv::Point2d seed_pixel = pixel;
    if (raw) {
      Vector3 bearing;
      if (!raw->rig().UnprojectLeft({pixel.x, pixel.y}, bearing) ||
          bearing.z() < .25)
        continue;
      seed_pixel = {camera.fx * bearing.x() / bearing.z() + camera.cx,
                    camera.fy * bearing.y() / bearing.z() + camera.cy};
    }
    object_points.emplace_back(point.x(), point.y(), point.z());
    image_points.push_back(seed_pixel);
    correspondence.push_back(static_cast<int>(i));
  }
  if (object_points.size() < kMinimumInliers) return {};
  std::vector<int> pnp_inliers;
  const CameraPose pose =
      PoseFromPnP(object_points, image_points, camera, pnp_inliers);
  for (int index : pnp_inliers) inlier_matches.push_back(correspondence[index]);
  return pose;
}

loop_geometry_internal::RefinementResult RefineDirection(
    const Camera& camera, const LoopFeatures& source,
    const LoopFeatures& target, const std::vector<Match>& matches,
    const std::vector<int>& inliers, bool forward, const CameraPose& initial,
    const std::function<void()>& checkpoint,
    const std::shared_ptr<const StereoModelContext>& raw) {
  std::vector<Vector3> points;
  std::vector<Observation> observations;
  for (int index : inliers) {
    const Match& match = matches[index];
    const int source_index = forward ? match.reference : match.current;
    const int target_index = forward ? match.current : match.reference;
    points.push_back(source.camera_points[source_index]);
    observations.push_back(target.observations[target_index]);
  }
  return loop_geometry_internal::RefineStereoPose(camera, points, observations,
                                                  initial, checkpoint, raw);
}

loop_geometry_internal::RefinementResult RefineFourViews(
    const Camera& camera, const LoopFeatures& reference,
    const LoopFeatures& current, const std::vector<Match>& matches,
    const std::vector<int>& inliers, const CameraPose& initial,
    const std::function<void()>& checkpoint,
    const std::shared_ptr<const StereoModelContext>& raw) {
  std::vector<Vector3> reference_points, current_points;
  std::vector<Observation> reference_observations, current_observations;
  for (int index : inliers) {
    const Match& match = matches[index];
    reference_points.push_back(reference.camera_points[match.reference]);
    current_points.push_back(current.camera_points[match.current]);
    reference_observations.push_back(reference.observations[match.reference]);
    current_observations.push_back(current.observations[match.current]);
  }
  return loop_geometry_internal::RefineFourViewPose(
      camera, reference_points, reference_observations, current_points,
      current_observations, initial, checkpoint, raw);
}

double RotationDistance(const Matrix3& rotation) {
  return Eigen::AngleAxisd(rotation).angle();
}

struct Residuals {
  double reference_left = std::numeric_limits<double>::infinity();
  double reference_right = std::numeric_limits<double>::infinity();
  double current_left = std::numeric_limits<double>::infinity();
  double current_right = std::numeric_limits<double>::infinity();
  bool positive = false;
};

Residuals Measure(const Camera& camera, const LoopFeatures& reference,
                  const LoopFeatures& current, const Match& match,
                  const CameraPose& pose, const StereoModelContext* raw) {
  Residuals result;
  if (!reference.depth_valid[match.reference] ||
      !current.depth_valid[match.current])
    return result;
  const Vector3 ref = reference.camera_points[match.reference];
  const Vector3 cur = current.camera_points[match.current];
  const Vector3 predicted_current = pose.Transform(ref);
  const Vector3 predicted_reference =
      pose.rotation.transpose() * (cur - pose.translation);
  const auto& ref_obs = reference.observations[match.reference];
  const auto& cur_obs = current.observations[match.current];
  const auto project = [&](const Vector3& point, Eigen::Vector2d& l,
                           Eigen::Vector2d& r) {
    if (raw)
      return raw->rig().ProjectLeft(point, l) &&
             raw->rig().ProjectRight(point, r);
    if (point.z() <= 0) return false;
    l = {camera.fx * point.x() / point.z() + camera.cx,
         camera.fy * point.y() / point.z() + camera.cy};
    r = {l.x() - camera.fx * camera.baseline / point.z(), l.y()};
    return true;
  };
  Eigen::Vector2d current_left, current_right, ref_left, ref_right;
  result.positive = project(predicted_current, current_left, current_right) &&
                    project(predicted_reference, ref_left, ref_right);
  if (!result.positive) return result;
  result.reference_left = std::hypot(ref_left.x() - ref_obs.pixel.x,
                                     ref_left.y() - ref_obs.pixel.y);
  result.reference_right = std::hypot(ref_right.x() - ref_obs.right,
                                      ref_right.y() - ref_obs.right_y);
  result.current_left = std::hypot(current_left.x() - cur_obs.pixel.x,
                                   current_left.y() - cur_obs.pixel.y);
  result.current_right = std::hypot(current_right.x() - cur_obs.right,
                                    current_right.y() - cur_obs.right_y);
  return result;
}

int GridCell(const cv::Point2f& pixel, const cv::Size& size) {
  const int column =
      std::clamp(static_cast<int>(4.0 * pixel.x / size.width), 0, 3);
  const int row =
      std::clamp(static_cast<int>(3.0 * pixel.y / size.height), 0, 2);
  return row * 4 + column;
}

bool Coverage(const LoopFeatures& features, const std::vector<Match>& matches,
              const std::vector<int>& inliers, bool reference) {
  std::array<unsigned char, 12> cells{};
  double min_x = std::numeric_limits<double>::infinity(), max_x = -min_x,
         min_y = min_x, max_y = -min_x;
  for (int index : inliers) {
    const int feature =
        reference ? matches[index].reference : matches[index].current;
    const cv::Point2f pixel = features.observations[feature].pixel;
    cells[GridCell(pixel, features.image_size)] = 1;
    min_x = std::min(min_x, static_cast<double>(pixel.x));
    max_x = std::max(max_x, static_cast<double>(pixel.x));
    min_y = std::min(min_y, static_cast<double>(pixel.y));
    max_y = std::max(max_y, static_cast<double>(pixel.y));
  }
  return std::count(cells.begin(), cells.end(), 1) >= 6 &&
         max_x - min_x >= .30 * features.image_size.width &&
         max_y - min_y >= .25 * features.image_size.height;
}

double MedianValue(std::vector<double> errors) {
  if (errors.empty()) return std::numeric_limits<double>::infinity();
  const size_t middle = errors.size() / 2;
  std::nth_element(errors.begin(), errors.begin() + middle, errors.end());
  double median = errors[middle];
  if (errors.size() % 2 == 0) {
    const double lower =
        *std::max_element(errors.begin(), errors.begin() + middle);
    median = (median + lower) * .5;
  }
  return median;
}
bool MedianWithin(std::vector<double> errors) {
  return MedianValue(std::move(errors)) <= kMaximumMedianReprojectionError;
}
double CoverageFraction(const LoopFeatures& features,
                        const std::vector<Match>& matches,
                        const std::vector<int>& inliers, bool reference) {
  std::array<unsigned char, 12> cells{};
  if (features.image_size.width <= 0 || features.image_size.height <= 0)
    return 0;
  for (int index : inliers) {
    const int feature =
        reference ? matches[index].reference : matches[index].current;
    cells[GridCell(features.observations[feature].pixel, features.image_size)] =
        1;
  }
  return static_cast<double>(std::count(cells.begin(), cells.end(), 1)) / 12.;
}

void Checkpoint(const std::function<void()>& checkpoint) {
  if (checkpoint) checkpoint();
}
}  // namespace

LoopGeometryResult VerifyStereoLoop(
    const Camera& camera, const LoopFeatures& reference,
    const LoopFeatures& current, const StereoMapFusion& fusion,
    const std::function<void()>& checkpoint, FeatureParallelExecutor* parallel,
    std::shared_ptr<const StereoModelContext> raw) {
  RngScope rng_scope;
  LoopGeometryResult result;
  result.reference = reference.frame;
  result.current = current.frame;
  result.constraint.reference = reference.frame;
  result.constraint.current = current.frame;
  result.constraint.reference_timestamp = reference.timestamp;
  result.constraint.current_timestamp = current.timestamp;
  if (!ValidFeatures(reference) || !ValidFeatures(current)) {
    result.reason = "invalid feature arrays or descriptors";
    result.constraint.reason = result.reason;
    return result;
  }
  if (!std::isfinite(camera.fx) || !std::isfinite(camera.fy) ||
      !std::isfinite(camera.cx) || !std::isfinite(camera.cy) ||
      !std::isfinite(camera.baseline) || camera.fx <= 0 || camera.fy <= 0 ||
      camera.baseline <= 0) {
    result.reason = "invalid camera";
    result.constraint.reason = result.reason;
    return result;
  }
  if (!ValidStereoMeasurements(reference, bool(raw)) ||
      !ValidStereoMeasurements(current, bool(raw))) {
    result.reason = "invalid stereo measurement";
    result.constraint.reason = result.reason;
    return result;
  }
  Checkpoint(checkpoint);
  std::vector<Match> matches =
      MatchDescriptors(reference, current, fusion, parallel);
  result.matches = static_cast<int>(matches.size());
  result.constraint.matches = result.matches;
  std::vector<int> forward_inliers, reverse_inliers;
  CameraPose forward, reverse;
  auto estimate = [&](size_t begin, size_t end) {
    for (size_t index = begin; index < end; ++index) {
      if (index == 0)
        forward = EstimatePnP(camera, reference, current, matches, true,
                              forward_inliers, raw.get());
      else
        reverse = EstimatePnP(camera, current, reference, matches, false,
                              reverse_inliers, raw.get());
    }
  };
  if (parallel)
    parallel->Run(2, estimate);
  else
    estimate(0, 2);
  Checkpoint(checkpoint);
  result.inliers = static_cast<int>(
      std::min(forward_inliers.size(), reverse_inliers.size()));
  result.constraint.inliers = result.inliers;
  if (forward_inliers.size() < kMinimumInliers ||
      reverse_inliers.size() < kMinimumInliers) {
    result.reason = "insufficient bidirectional stereo inliers";
    result.constraint.reason = result.reason;
    return result;
  }

  loop_geometry_internal::RefinementResult refined_forward_result,
      refined_reverse_result;
  auto refine = [&](size_t begin, size_t end) {
    for (size_t index = begin; index < end; ++index) {
      if (index == 0)
        refined_forward_result =
            RefineDirection(camera, reference, current, matches,
                            forward_inliers, true, forward, checkpoint, raw);
      else
        refined_reverse_result =
            RefineDirection(camera, current, reference, matches,
                            reverse_inliers, false, reverse, checkpoint, raw);
    }
  };
  if (parallel)
    parallel->Run(2, refine);
  else
    refine(0, 2);
  if (!refined_forward_result.usable || !refined_reverse_result.usable) {
    result.reason = "directional stereo refinement unusable";
    result.constraint.reason = result.reason;
    return result;
  }
  const CameraPose& refined_forward = refined_forward_result.pose;
  const CameraPose& refined_reverse = refined_reverse_result.pose;
  if (!refined_forward.rotation.allFinite() ||
      !refined_reverse.rotation.allFinite() ||
      !refined_forward.translation.allFinite() ||
      !refined_reverse.translation.allFinite()) {
    result.reason = "stereo pose refinement failed";
    result.constraint.reason = result.reason;
    return result;
  }
  if ((refined_reverse.rotation * refined_forward.rotation).allFinite() &&
      ((refined_reverse.rotation * refined_forward.translation +
        refined_reverse.translation)
               .norm() > kMaximumPoseTranslationError ||
       RotationDistance(refined_reverse.rotation * refined_forward.rotation) >
           kMaximumPoseRotationError)) {
    result.reason = "refined forward and reverse pose inconsistency";
    result.constraint.reason = result.reason;
    return result;
  }

  std::unordered_set<int> reverse_set(reverse_inliers.begin(),
                                      reverse_inliers.end());
  std::vector<int> common;
  for (int index : forward_inliers)
    if (reverse_set.count(index)) common.push_back(index);
  CameraPose inverse_refined_reverse;
  inverse_refined_reverse.rotation = refined_reverse.rotation.transpose();
  inverse_refined_reverse.translation =
      -inverse_refined_reverse.rotation * refined_reverse.translation;
  std::vector<int> common_geometric;
  for (int index : common) {
    const Residuals forward_errors = Measure(
        camera, reference, current, matches[index], refined_forward, raw.get());
    const Residuals reverse_errors =
        Measure(camera, reference, current, matches[index],
                inverse_refined_reverse, raw.get());
    const auto within_gates = [](const Residuals& errors) {
      return errors.positive &&
             errors.reference_left <= kMaximumReprojectionError &&
             errors.reference_right <= kMaximumReprojectionError &&
             errors.current_left <= kMaximumReprojectionError &&
             errors.current_right <= kMaximumReprojectionError;
    };
    if (within_gates(forward_errors) && within_gates(reverse_errors))
      common_geometric.push_back(index);
  }
  if (common_geometric.size() < kMinimumInliers) {
    result.reason = "insufficient common bidirectional inliers";
    result.constraint.reason = result.reason;
    return result;
  }
  const auto joint_result =
      RefineFourViews(camera, reference, current, matches, common_geometric,
                      refined_forward, checkpoint, raw);
  if (!joint_result.usable) {
    result.reason = "joint stereo refinement failed";
    result.constraint.reason = result.reason;
    return result;
  }
  const CameraPose& joint = joint_result.pose;

  std::vector<int> geometric_inliers;
  std::array<std::vector<double>, 4> residuals;
  for (size_t i = 0; i < matches.size(); ++i) {
    const Residuals errors =
        Measure(camera, reference, current, matches[i], joint, raw.get());
    if (!errors.positive || errors.reference_left > kMaximumReprojectionError ||
        errors.reference_right > kMaximumReprojectionError ||
        errors.current_left > kMaximumReprojectionError ||
        errors.current_right > kMaximumReprojectionError)
      continue;
    geometric_inliers.push_back(static_cast<int>(i));
    residuals[0].push_back(errors.reference_left);
    residuals[1].push_back(errors.reference_right);
    residuals[2].push_back(errors.current_left);
    residuals[3].push_back(errors.current_right);
  }
  result.inliers = static_cast<int>(geometric_inliers.size());
  result.constraint.inliers = result.inliers;
  if (result.inliers < kMinimumInliers) {
    result.reason = "fewer than 40 four-view geometric inliers";
    result.constraint.reason = result.reason;
    return result;
  }
  if (2 * result.inliers < result.matches) {
    result.reason = "inlier ratio below 50 percent";
    result.constraint.reason = result.reason;
    return result;
  }
  if (!Coverage(reference, matches, geometric_inliers, true) ||
      !Coverage(current, matches, geometric_inliers, false)) {
    result.reason = "insufficient image coverage";
    result.constraint.reason = result.reason;
    return result;
  }
  for (const auto& view_errors : residuals) {
    if (!MedianWithin(view_errors)) {
      result.reason = "median reprojection error exceeds 0.8 px";
      result.constraint.reason = result.reason;
      return result;
    }
  }
  result.current_from_reference = joint;
  result.accepted = true;
  result.reason = "accepted";
  result.constraint.current_from_reference = joint;
  result.constraint.matches = result.matches;
  result.constraint.inliers = result.inliers;
  result.constraint.coverage =
      std::min(CoverageFraction(reference, matches, geometric_inliers, true),
               CoverageFraction(current, matches, geometric_inliers, false));
  result.constraint.median_reprojection_px =
      std::max({MedianValue(residuals[0]), MedianValue(residuals[1]),
                MedianValue(residuals[2]), MedianValue(residuals[3])});
  result.constraint.accepted = true;
  result.constraint.reason = result.reason;
  constexpr double translation_sigma = .06, rotation_sigma = .015;
  result.constraint.information_diagonal = {
      1. / (translation_sigma * translation_sigma),
      1. / (translation_sigma * translation_sigma),
      1. / (translation_sigma * translation_sigma),
      1. / (rotation_sigma * rotation_sigma),
      1. / (rotation_sigma * rotation_sigma),
      1. / (rotation_sigma * rotation_sigma)};
  result.pairs.reserve(geometric_inliers.size());
  for (int index : geometric_inliers) {
    const Match& match = matches[index];
    result.pairs.push_back({match.reference, match.current,
                            match.reference_point, match.current_point});
  }
  constexpr size_t kMaxDisplayPixels = 120;
  const size_t stride =
      std::max<size_t>(1, (geometric_inliers.size() + kMaxDisplayPixels - 1) /
                              kMaxDisplayPixels);
  for (size_t i = 0; i < geometric_inliers.size(); i += stride) {
    const Match& match = matches[geometric_inliers[i]];
    if (match.reference < 0 || match.current < 0 ||
        match.reference >= static_cast<int>(reference.observations.size()) ||
        match.current >= static_cast<int>(current.observations.size()))
      continue;
    const auto& ref = reference.observations[match.reference];
    const auto& cur = current.observations[match.current];
    result.match_pixels.push_back(
        {ref.pixel.x, ref.pixel.y, cur.pixel.x, cur.pixel.y});
  }
  return result;
}

}  // namespace keyframe
