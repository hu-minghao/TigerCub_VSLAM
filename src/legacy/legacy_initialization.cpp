#include "extras/vslam_keyframe_localization/legacy.h"

KeyframeVslam::KeyframeVslam(fs::path output, Config config)
    : output_(std::move(output)),
      config_(config),
      orb_(cv::ORB::create(config.orb_features)) {
  fs::create_directories(output_);
}

void KeyframeVslam::set_intrinsics(const Intrinsics& intrinsics) {
  if (!records_.empty())
    throw std::runtime_error(
        "Camera intrinsics cannot change after processing starts");
  intrinsics_ = intrinsics;
}

FrameData KeyframeVslam::extract_ros_frame(int id, double stamp,
                                           const cv::Mat& image) {
  FrameData frame;
  frame.id = id;
  frame.stamp = stamp;
  if (image.channels() == 1)
    cv::cvtColor(image, frame.image, cv::COLOR_GRAY2BGR);
  else if (image.channels() == 4)
    cv::cvtColor(image, frame.image, cv::COLOR_BGRA2BGR);
  else
    frame.image = image.clone();
  cv::Mat gray;
  cv::cvtColor(frame.image, gray, cv::COLOR_BGR2GRAY);
  orb_->detectAndCompute(gray, cv::noArray(), frame.keypoints,
                         frame.descriptors);
  return frame;
}

ProcessResult KeyframeVslam::process(const FrameData& frame) {
  if (frame.keypoints.size() < 8 || frame.descriptors.rows < 8)
    return record_failure(frame,
                          "tracking_lost: fewer than eight image features");
  ProcessResult result;
  if (!initialized_)
    result = initialize(frame);
  else
    result = track(frame);
  last_result_ = result;
  write_outputs();
  return result;
}

void KeyframeVslam::reset() {
  initialized_ = false;
  first_frame_ = FrameData{};
  map_.clear();
  keyframes_.clear();
  records_.clear();
  next_map_id_ = 0;
  last_result_ = ProcessResult{};
  write_outputs();
}

ProcessResult KeyframeVslam::record_failure(const FrameData& frame,
                                            const std::string& status) {
  ProcessResult result;
  result.record.frame_id = frame.id;
  result.record.stamp = frame.stamp;
  result.record.status = status;
  result.record.map_size = static_cast<int>(map_.size());
  result.stages = {"Feature extraction", "Tracking failed", status};
  result.debug_image = annotate(frame, result.record, {});
  records_.push_back(result.record);
  last_result_ = result;
  write_outputs();
  return result;
}

ProcessResult KeyframeVslam::initialize(const FrameData& frame) {
  if (first_frame_.id < 0) {
    first_frame_ = frame;
    ProcessResult result;
    result.record.frame_id = frame.id;
    result.record.stamp = frame.stamp;
    result.record.status = "initialization: first frame buffered";
    result.record.map_size = 0;
    result.stages = {"1/2 Store first initialization frame",
                     "Waiting for a second view with enough parallax"};
    result.debug_image = annotate(frame, result.record, {});
    records_.push_back(result.record);
    return result;
  }
  const auto matches = match_features(first_frame_, frame, config_);
  if (matches.size() < static_cast<size_t>(config_.min_init_inliers)) {
    first_frame_ = frame;
    return record_failure(frame,
                          "initialization reset: too few two-view matches");
  }
  std::vector<cv::Point2f> first_pixels, second_pixels;
  for (const auto& match : matches) {
    first_pixels.push_back(first_frame_.keypoints[match.queryIdx].pt);
    second_pixels.push_back(frame.keypoints[match.trainIdx].pt);
  }
  cv::Mat mask;
  const cv::Mat essential =
      cv::findEssentialMat(first_pixels, second_pixels, intrinsics_.matrix(),
                           cv::RANSAC, .999, 1.5, mask);
  if (essential.empty())
    return record_failure(frame, "initialization failed: essential matrix");
  cv::Mat rotation, translation;
  const int recovered =
      cv::recoverPose(essential, first_pixels, second_pixels,
                      intrinsics_.matrix(), rotation, translation, mask);
  if (recovered < config_.min_init_inliers)
    return record_failure(
        frame, "initialization failed: cheirality inliers below threshold");
  Pose first_pose;
  Pose second_pose{eigen_rotation(rotation),
                   Vec3(translation.at<double>(0), translation.at<double>(1),
                        translation.at<double>(2))};
  Keyframe first_keyframe = make_keyframe(first_frame_, first_pose);
  Keyframe second_keyframe = make_keyframe(frame, second_pose);
  keyframes_.push_back(std::move(first_keyframe));
  keyframes_.push_back(std::move(second_keyframe));
  std::vector<int> accepted_features;
  for (size_t i = 0; i < matches.size(); ++i) {
    if (!mask.empty() && !mask.at<unsigned char>(static_cast<int>(i))) continue;
    const auto& match = matches[i];
    Vec3 point;
    if (!valid_triangulation(first_pose, second_pose,
                             first_frame_.keypoints[match.queryIdx].pt,
                             frame.keypoints[match.trainIdx].pt, point))
      continue;
    MapPoint map_point;
    map_point.id = next_map_id_++;
    map_point.xyz = point;
    map_point.descriptor = frame.descriptors.row(match.trainIdx).clone();
    map_point.observations[0] = match.queryIdx;
    map_point.observations[1] = match.trainIdx;
    keyframes_[0].point_ids[match.queryIdx] = map_point.id;
    keyframes_[1].point_ids[match.trainIdx] = map_point.id;
    accepted_features.push_back(match.trainIdx);
    map_.push_back(std::move(map_point));
  }
  if (map_.size() < static_cast<size_t>(config_.min_init_inliers)) {
    map_.clear();
    keyframes_.clear();
    next_map_id_ = 0;
    first_frame_ = frame;
    return record_failure(
        frame, "initialization failed: too few valid triangulated points");
  }
  initialized_ = true;
  for (auto iterator = records_.rbegin(); iterator != records_.rend();
       ++iterator)
    if (iterator->frame_id == first_frame_.id) {
      iterator->pose = first_pose;
      iterator->pose_valid = true;
      iterator->keyframe = true;
      iterator->status = "initialized: anchor keyframe";
      iterator->map_size = static_cast<int>(map_.size());
      break;
    }
  FrameRecord record;
  record.frame_id = frame.id;
  record.stamp = frame.stamp;
  record.pose = second_pose;
  record.pose_valid = true;
  record.keyframe = true;
  record.reference_keyframe = 0;
  record.tracked = static_cast<int>(matches.size());
  record.inliers = static_cast<int>(map_.size());
  record.new_points = static_cast<int>(map_.size());
  record.map_size = static_cast<int>(map_.size());
  record.status = "initialized: second keyframe";
  record.keyframe_reason = "two-frame initialization";
  records_.push_back(record);
  const BAStats ba = local_bundle_adjustment();
  record.ba_window = ba.window;
  record.ba_before = ba.before;
  record.ba_after = ba.after;
  record.pose = keyframes_.back().pose;
  records_.back() = record;
  ProcessResult result;
  result.record = record;
  result.stages = {
      "1/5 Match initialization frames: " + std::to_string(matches.size()),
      "2/5 Estimate essential matrix with RANSAC",
      "3/5 Recover relative rotation and unit translation",
      "4/5 Triangulate initial map: " + std::to_string(map_.size()) + " points",
      "5/5 Local BA over " + std::to_string(ba.window) + " keyframes: " +
          number(ba.before) + " -> " + number(ba.after) + " px"};
  result.debug_image = annotate(frame, record, accepted_features);
  return result;
}

Keyframe KeyframeVslam::make_keyframe(const FrameData& frame,
                                      const Pose& pose) const {
  Keyframe keyframe;
  keyframe.frame_id = frame.id;
  keyframe.stamp = frame.stamp;
  keyframe.pose = pose;
  keyframe.image = frame.image.clone();
  keyframe.keypoints = frame.keypoints;
  keyframe.descriptors = frame.descriptors.clone();
  keyframe.point_ids.assign(frame.keypoints.size(), -1);
  return keyframe;
}
