#include "extras/vslam_keyframe_localization/legacy.h"

Pose KeyframeVslam::predicted_pose() const {
  std::array<const Pose*, 2> recent{};
  int count = 0;
  for (auto iterator = records_.rbegin();
       iterator != records_.rend() && count < 2; ++iterator)
    if (iterator->pose_valid) recent[count++] = &iterator->pose;
  if (!count) return Pose{};
  if (count == 1) return *recent[0];
  const Pose& last = *recent[0];
  const Pose& previous = *recent[1];
  const Mat3 delta_rotation = last.R * previous.R.transpose();
  const Vec3 delta_translation = last.t - delta_rotation * previous.t;
  return {delta_rotation * last.R, delta_rotation * last.t + delta_translation};
}

KeyframeVslam::TrackState KeyframeVslam::solve_map_pnp(
    const FrameData& frame) const {
  TrackState state;
  state.point_ids.assign(frame.keypoints.size(), -1);
  if (map_.empty()) throw std::runtime_error("Map is empty");
  FrameData map_features;
  std::vector<int> descriptor_to_point;
  std::vector<cv::Mat> descriptor_rows;
  // Match against the local covisible map.  Searching the whole accumulated
  // map makes repeated ORB descriptors suppress valid ratio-test matches as
  // the map grows, which causes avoidable long-sequence tracking loss.
  std::vector<unsigned char> local(map_.size(), 0);
  const int first_keyframe = std::max(
      0, static_cast<int>(keyframes_.size()) - config_.reference_search_window);
  for (int keyframe = first_keyframe;
       keyframe < static_cast<int>(keyframes_.size()); ++keyframe)
    for (int point : keyframes_[keyframe].point_ids)
      if (point >= 0 && point < static_cast<int>(local.size()))
        local[point] = 1;
  for (size_t point = 0; point < map_.size(); ++point)
    if (local[point] && !map_[point].descriptor.empty()) {
      map_features.keypoints.emplace_back(cv::Point2f(), 1.f);
      descriptor_rows.push_back(map_[point].descriptor);
      descriptor_to_point.push_back(static_cast<int>(point));
    }
  if (descriptor_rows.size() < static_cast<size_t>(config_.min_pnp_inliers))
    throw std::runtime_error("too few local-map descriptors");
  cv::vconcat(descriptor_rows, map_features.descriptors);
  const auto matches = match_features(map_features, frame, config_);
  state.matches = static_cast<int>(matches.size());
  if (matches.size() < static_cast<size_t>(config_.min_pnp_inliers))
    throw std::runtime_error("too few map-to-frame descriptor matches");
  std::vector<cv::Point3f> object_points;
  std::vector<cv::Point2f> image_points;
  std::vector<int> candidate_points, candidate_features;
  for (const auto& match : matches) {
    const int point_index = descriptor_to_point[match.queryIdx];
    const Vec3& point = map_[point_index].xyz;
    object_points.emplace_back(point.x(), point.y(), point.z());
    image_points.push_back(frame.keypoints[match.trainIdx].pt);
    candidate_points.push_back(point_index);
    candidate_features.push_back(match.trainIdx);
  }
  const Pose seed = predicted_pose();
  cv::Mat rotation_vector, translation_vector;
  cv::Rodrigues(cv_rotation(seed.R), rotation_vector);
  translation_vector =
      (cv::Mat_<double>(3, 1) << seed.t.x(), seed.t.y(), seed.t.z());
  cv::Mat inlier_indices;
  const bool solved =
      cv::solvePnPRansac(object_points, image_points, intrinsics_.matrix(),
                         cv::Mat(), rotation_vector, translation_vector, true,
                         100, config_.pnp_reprojection_px, .999, inlier_indices,
                         cv::SOLVEPNP_ITERATIVE);
  if (!solved || inlier_indices.rows < config_.min_pnp_inliers)
    throw std::runtime_error("PnP RANSAC failed or returned too few inliers");
  std::vector<cv::Point3f> inlier_object;
  std::vector<cv::Point2f> inlier_image;
  for (int row = 0; row < inlier_indices.rows; ++row) {
    const int candidate = inlier_indices.at<int>(row);
    inlier_object.push_back(object_points[candidate]);
    inlier_image.push_back(image_points[candidate]);
  }
  cv::solvePnP(inlier_object, inlier_image, intrinsics_.matrix(), cv::Mat(),
               rotation_vector, translation_vector, true,
               cv::SOLVEPNP_ITERATIVE);
  cv::Mat rotation;
  cv::Rodrigues(rotation_vector, rotation);
  state.pose = {
      eigen_rotation(rotation),
      Vec3(translation_vector.at<double>(0), translation_vector.at<double>(1),
           translation_vector.at<double>(2))};
  double sum = 0;
  for (int row = 0; row < inlier_indices.rows; ++row) {
    const int candidate = inlier_indices.at<int>(row);
    const int point_index = candidate_points[candidate];
    const int feature_index = candidate_features[candidate];
    state.point_ids[feature_index] = point_index;
    const Vec2 error = project(state.pose, map_[point_index].xyz, intrinsics_) -
                       Vec2(frame.keypoints[feature_index].pt.x,
                            frame.keypoints[feature_index].pt.y);
    sum += error.squaredNorm();
  }
  state.inliers = inlier_indices.rows;
  state.rmse = std::sqrt(sum / std::max(1, state.inliers));
  return state;
}

ProcessResult KeyframeVslam::track(const FrameData& frame) {
  ProcessResult result;
  TrackState tracking;
  try {
    tracking = solve_map_pnp(frame);
  } catch (const std::exception& error) {
    return record_failure(frame, "tracking_lost: " + std::string(error.what()));
  }
  std::string reason;
  double decision_parallax = 0;
  const bool make_keyframe_now =
      should_insert_keyframe(frame, tracking, reason, decision_parallax);
  FrameRecord record;
  record.frame_id = frame.id;
  record.stamp = frame.stamp;
  record.pose = tracking.pose;
  record.pose_valid = true;
  record.tracked = tracking.matches;
  record.inliers = tracking.inliers;
  record.pnp_rmse = tracking.rmse;
  record.keyframe = make_keyframe_now;
  record.keyframe_reason = reason;
  record.status = make_keyframe_now ? "tracking: promoted to keyframe"
                                    : "tracking: normal frame";
  std::vector<int> accepted;
  for (size_t i = 0; i < tracking.point_ids.size(); ++i)
    if (tracking.point_ids[i] >= 0) accepted.push_back(i);
  if (make_keyframe_now) {
    double reference_parallax = 0;
    int reference_matches = 0;
    const int reference = choose_reference(
        frame, tracking.pose, reference_parallax, reference_matches);
    if (reference < 0) {
      record.keyframe = false;
      record.status = "tracking: normal frame (no useful mapping reference)";
      record.keyframe_reason = "no reference with enough shared features";
    } else {
      record.reference_keyframe = keyframes_[reference].frame_id;
      record.new_points = expand_map(frame, tracking, reference);
      records_.push_back(record);
      const BAStats ba = local_bundle_adjustment();
      record.ba_window = ba.window;
      record.ba_before = ba.before;
      record.ba_after = ba.after;
      record.pose = keyframes_.back().pose;
      record.map_size = static_cast<int>(map_.size());
      records_.back() = record;
      result.record = record;
      result.stages = {
          "1/6 Match current frame to map: " + std::to_string(tracking.matches),
          "2/6 PnP RANSAC inliers: " + std::to_string(tracking.inliers) +
              ", RMSE " + number(tracking.rmse) + " px",
          "3/6 Keyframe decision: " + reason + ", parallax " +
              number(decision_parallax) + " deg",
          "4/6 Reference KF " + std::to_string(record.reference_keyframe) +
              ": " + std::to_string(reference_matches) + " matches, " +
              number(reference_parallax) + " deg",
          "5/6 Triangulate and add " + std::to_string(record.new_points) +
              " map points",
          "6/6 Local BA window " + std::to_string(ba.window) + ": " +
              number(ba.before) + " -> " + number(ba.after) + " px"};
      result.debug_image = annotate(frame, record, accepted);
      return result;
    }
  }
  record.map_size = static_cast<int>(map_.size());
  records_.push_back(record);
  result.record = record;
  result.stages = {
      "1/4 Match current frame to accumulated map: " +
          std::to_string(tracking.matches),
      "2/4 PnP RANSAC + nonlinear refinement: " +
          std::to_string(tracking.inliers) + " inliers",
      "3/4 Pose-only tracking RMSE: " + number(tracking.rmse) + " px",
      "4/4 Normal frame: " + record.keyframe_reason + "; map is not expanded"};
  result.debug_image = annotate(frame, record, accepted);
  return result;
}
