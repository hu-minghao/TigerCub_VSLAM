#include "extras/vslam_keyframe_localization/loop_features.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <opencv2/features2d.hpp>
#include <stdexcept>
#include <tuple>
#include <unordered_set>
#include <vector>

#include "extras/vslam_keyframe_localization/stereo_model_context.h"

namespace keyframe {
namespace {
constexpr uint64_t kLoopSeedBase = 0x9e3779b97f4a7c15ULL;
constexpr double kAssociationRadiusSquared = 4.0;

class OpenCvRngScope {
 public:
  explicit OpenCvRngScope(uint64_t seed) : state_(cv::theRNG().state) {
    cv::theRNG().state = seed;
  }
  ~OpenCvRngScope() { cv::theRNG().state = state_; }

  OpenCvRngScope(const OpenCvRngScope&) = delete;
  OpenCvRngScope& operator=(const OpenCvRngScope&) = delete;

 private:
  uint64_t state_;
};

uint64_t FrameSeed(int frame, int ordinal) {
  return kLoopSeedBase ^
         (static_cast<uint64_t>(static_cast<uint32_t>(frame)) << 32) ^
         static_cast<uint32_t>(ordinal);
}

struct Association {
  double distance_squared = 0.0;
  int point = -1;
  size_t feature_index = 0;
  size_t observation_index = 0;
};

void AssociateMapPoints(const StereoFrame& frame, LoopFeatures& features) {
  std::vector<Association> candidates;
  for (size_t feature_index = 0; feature_index < features.keypoints.size();
       ++feature_index) {
    const cv::Point2f pixel = features.keypoints[feature_index].pt;
    for (size_t observation_index = 0;
         observation_index < frame.observations.size(); ++observation_index) {
      const Observation& observation = frame.observations[observation_index];
      if (observation.point < 0) continue;
      const double dx = static_cast<double>(pixel.x) - observation.pixel.x;
      const double dy = static_cast<double>(pixel.y) - observation.pixel.y;
      const double distance_squared = dx * dx + dy * dy;
      if (distance_squared <= kAssociationRadiusSquared) {
        candidates.push_back({distance_squared, observation.point,
                              feature_index, observation_index});
      }
    }
  }
  std::sort(candidates.begin(), candidates.end(),
            [](const Association& lhs, const Association& rhs) {
              return std::tie(lhs.distance_squared, lhs.point,
                              lhs.feature_index, lhs.observation_index) <
                     std::tie(rhs.distance_squared, rhs.point,
                              rhs.feature_index, rhs.observation_index);
            });

  std::vector<unsigned char> feature_used(features.keypoints.size(), 0);
  std::vector<unsigned char> observation_used(frame.observations.size(), 0);
  std::unordered_set<int> assigned_points;
  for (const Association& candidate : candidates) {
    if (feature_used[candidate.feature_index] ||
        observation_used[candidate.observation_index] ||
        assigned_points.find(candidate.point) != assigned_points.end()) {
      continue;
    }
    features.observations[candidate.feature_index].point = candidate.point;
    feature_used[candidate.feature_index] = 1;
    observation_used[candidate.observation_index] = 1;
    assigned_points.insert(candidate.point);
  }
}

LoopFeatures DescribeLoopImage(const cv::Mat& image, const StereoFrame& frame,
                               int ordinal, int feature_count) {
  LoopFeatures result;
  result.frame = frame.id;
  result.ordinal = ordinal;
  result.timestamp = frame.timestamp;
  result.image_size = image.size();
  const cv::Ptr<cv::ORB> orb = cv::ORB::create(feature_count);
  orb->detectAndCompute(image, cv::noArray(), result.keypoints,
                        result.descriptors);
  result.descriptors = result.descriptors.clone();
  if (result.keypoints.size() != static_cast<size_t>(result.descriptors.rows))
    throw std::runtime_error("ORB descriptors and keypoints are misaligned");
  return result;
}

}  // namespace

cv::Mat ExtractLoopDescriptors(const cv::Mat& left, const StereoFrame& frame,
                               int ordinal, int feature_count) {
  OpenCvRngScope rng_scope(FrameSeed(frame.id, ordinal));
  if (left.empty() || left.type() != CV_8UC1)
    throw std::invalid_argument(
        "Loop descriptor extraction requires a grayscale image");
  return DescribeLoopImage(left, frame, ordinal, feature_count).descriptors;
}

LoopFeatures ExtractLoopFeatures(
    const Camera& camera, const StereoImages& images, const StereoFrame& frame,
    int ordinal, FeatureParallelExecutor* parallel, int feature_count,
    std::shared_ptr<const StereoModelContext> raw) {
  OpenCvRngScope rng_scope(FrameSeed(frame.id, ordinal));
  if (images.left.empty() || images.right.empty() ||
      images.left.size() != images.right.size() ||
      images.left.type() != CV_8UC1 || images.right.type() != CV_8UC1) {
    throw std::invalid_argument(
        "Loop feature extraction requires matching grayscale stereo images");
  }
  if (!std::isfinite(camera.fx) || !std::isfinite(camera.fy) ||
      !std::isfinite(camera.cx) || !std::isfinite(camera.cy) ||
      !std::isfinite(camera.baseline) || camera.fx <= 0.0 || camera.fy <= 0.0 ||
      camera.baseline <= 0.0) {
    throw std::invalid_argument(
        "Loop feature extraction requires a valid camera");
  }

  LoopFeatures result =
      DescribeLoopImage(images.left, frame, ordinal, feature_count);
  result.observations.reserve(result.keypoints.size());
  for (const cv::KeyPoint& keypoint : result.keypoints) {
    result.observations.push_back({-1, keypoint.pt, -1.0F});
  }
  StereoFrontend(camera, false, parallel, raw)
      .MatchStereo(images, result.observations, false);
  AssociateMapPoints(frame, result);

  result.camera_points.assign(result.keypoints.size(), Vector3::Zero());
  result.depth_valid.assign(result.keypoints.size(), 0);
  for (size_t i = 0; i < result.observations.size(); ++i) {
    const Observation& observation = result.observations[i];
    if (raw) {
      result.depth_valid[i] =
          observation.right >= 0 &&
          raw->rig().Triangulate({observation.pixel.x, observation.pixel.y},
                                 {observation.right, observation.right_y}, .3,
                                 65, result.camera_points[i]);
      continue;
    }
    const double disparity = observation.pixel.x - observation.right;
    if (observation.right < 0.0F || !std::isfinite(disparity) ||
        disparity <= 0.0) {
      continue;
    }
    const double depth = camera.fx * camera.baseline / disparity;
    if (!std::isfinite(depth) || depth <= 0.0) {
      continue;
    }
    const Vector3 point((observation.pixel.x - camera.cx) * depth / camera.fx,
                        (observation.pixel.y - camera.cy) * depth / camera.fy,
                        depth);
    if (!point.allFinite() || point.z() <= 0.0) continue;
    result.camera_points[i] = point;
    result.depth_valid[i] = 1;
  }
  return result;
}

}  // namespace keyframe
