#include <cmath>
#include <iostream>
#include <opencv2/core.hpp>
#include <opencv2/features2d.hpp>
#include <stdexcept>
#include <string>
#include <vector>

#include "extras/vslam_keyframe_localization/global_loop_detector.h"

namespace {
using keyframe::Camera;
using keyframe::StereoFrame;
using keyframe::StereoImages;

void Check(bool condition, const std::string& message) {
  if (!condition) throw std::runtime_error(message);
}

StereoImages RepeatedStereoImage() {
  StereoImages images;
  images.left.create(240, 320, CV_8U);
  cv::RNG rng(0x51a7);
  rng.fill(images.left, cv::RNG::UNIFORM, 0, 256);
  images.right = cv::Mat::zeros(images.left.size(), CV_8U);
  images.left(cv::Rect(8, 0, 312, 240))
      .copyTo(images.right(cv::Rect(0, 0, 312, 240)));
  return images;
}

std::pair<cv::KeyPoint, cv::KeyPoint> DistinctKeypoints(const cv::Mat& image) {
  std::vector<cv::KeyPoint> keypoints;
  cv::ORB::create(2000)->detect(image, keypoints);
  for (size_t first = 0; first < keypoints.size(); ++first) {
    for (size_t second = first + 1; second < keypoints.size(); ++second) {
      if (cv::norm(keypoints[first].pt - keypoints[second].pt) > 10.0) {
        return {keypoints[first], keypoints[second]};
      }
    }
  }
  throw std::runtime_error("The image must contain separated ORB keypoints");
}

void DuplicateMapIdsAssociateAtMostOnce() {
  const Camera camera{250, 250, 160, 120, 0.12};
  const StereoImages images = RepeatedStereoImage();
  const auto keypoints = DistinctKeypoints(images.left);
  StereoFrame frame;
  frame.id = 7;
  frame.timestamp = 100;
  frame.observations.push_back({42, keypoints.first.pt, -1.0F});
  frame.observations.push_back({42, keypoints.second.pt, -1.0F});
  const auto features = keyframe::ExtractLoopFeatures(camera, images, frame, 3);

  size_t assignments = 0;
  size_t unmapped = 0;
  for (const auto& observation : features.observations) {
    if (observation.point == 42) ++assignments;
    if (observation.point < 0) ++unmapped;
  }
  Check(assignments == 1,
        "A positive map point ID may associate with at most one ORB feature");
  Check(unmapped > 1,
        "Unmapped ORB features must remain individually unassociated");
}

void MapIdTieChoosesLowerId() {
  const Camera camera{250, 250, 160, 120, 0.12};
  const StereoImages images = RepeatedStereoImage();
  const auto keypoints = DistinctKeypoints(images.left);
  StereoFrame frame;
  frame.id = 9;
  frame.observations.push_back({9, keypoints.first.pt, -1.0F});
  frame.observations.push_back({4, keypoints.first.pt, -1.0F});
  const auto features = keyframe::ExtractLoopFeatures(camera, images, frame, 4);

  size_t lower_id_assignments = 0;
  size_t other_assignments = 0;
  for (const auto& observation : features.observations) {
    if (observation.point == 4) ++lower_id_assignments;
    if (observation.point == 9) ++other_assignments;
  }
  Check(lower_id_assignments == 1 && other_assignments == 0,
        "Equal-distance map matches must choose the lower point ID");
}

void RawStereoPointsAreValidAndPoseIndependent() {
  const Camera camera{250, 250, 160, 120, 0.12};
  const StereoImages images = RepeatedStereoImage();
  StereoFrame first_frame;
  first_frame.id = 8;
  first_frame.timestamp = 200;
  StereoFrame changed_pose = first_frame;
  changed_pose.pose.rotation =
      Eigen::AngleAxisd(0.7, Eigen::Vector3d::UnitY()).toRotationMatrix();
  changed_pose.pose.translation = Eigen::Vector3d(25.0, -8.0, 3.0);

  const auto first =
      keyframe::ExtractLoopFeatures(camera, images, first_frame, 4);
  const auto second =
      keyframe::ExtractLoopFeatures(camera, images, changed_pose, 4);
  Check(first.depth_valid.size() == first.keypoints.size(),
        "Depth validity must align with the extracted keypoints");

  size_t valid_count = 0;
  size_t near_eight_pixel_disparity = 0;
  int expected_point = -1;
  for (size_t i = 0; i < first.depth_valid.size(); ++i) {
    Check(first.depth_valid[i] == second.depth_valid[i],
          "Changing only the input pose must not change stereo validity");
    Check((first.camera_points[i] - second.camera_points[i]).norm() < 1e-12,
          "Camera points must be independent of the input world pose");
    if (!first.depth_valid[i]) continue;

    ++valid_count;
    const double disparity =
        first.observations[i].pixel.x - first.observations[i].right;
    if (std::abs(disparity - 8.0) < 0.1) {
      ++near_eight_pixel_disparity;
      if (expected_point < 0) expected_point = static_cast<int>(i);
    }
  }
  Check(valid_count > 50,
        "The shifted stereo fixture must yield many valid depth points");
  Check(near_eight_pixel_disparity > valid_count * 8 / 10,
        "Valid matches must retain the fixture's approximately 8 px disparity");
  Check(expected_point >= 0,
        "The fixture must contain a disparity suitable for metric checking");

  const size_t index = static_cast<size_t>(expected_point);
  const cv::Point2f pixel = first.observations[index].pixel;
  const double expected_depth = camera.fx * camera.baseline / 8.0;
  const Eigen::Vector3d expected(
      (pixel.x - camera.cx) * expected_depth / camera.fx,
      (pixel.y - camera.cy) * expected_depth / camera.fy, expected_depth);
  Check((first.camera_points[index] - expected).norm() < 0.1,
        "Triangulated camera coordinates must match the known 8 px stereo "
        "measurement");
}
}  // namespace

int main() {
  try {
    DuplicateMapIdsAssociateAtMostOnce();
    MapIdTieChoosesLowerId();
    RawStereoPointsAreValidAndPoseIndependent();
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
  std::cout << "Global loop feature tests passed\n";
  return 0;
}
