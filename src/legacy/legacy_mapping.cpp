#include "extras/vslam_keyframe_localization/legacy.h"

bool KeyframeVslam::valid_triangulation(const Pose& first, const Pose& second,
                                        const cv::Point2f& a,
                                        const cv::Point2f& b,
                                        Vec3& point) const {
  if (!triangulate(first, second, a, b, intrinsics_, point)) return false;
  const Vec3 p0 = first.R * point + first.t, p1 = second.R * point + second.t;
  if (p0.z() <= 0 || p1.z() <= 0) return false;
  if ((project(first, point, intrinsics_) - Vec2(a.x, a.y)).norm() >
          config_.triangulation_reprojection_px ||
      (project(second, point, intrinsics_) - Vec2(b.x, b.y)).norm() >
          config_.triangulation_reprojection_px)
    return false;
  const double cosine =
      std::clamp((point - center(first))
                     .normalized()
                     .dot((point - center(second)).normalized()),
                 -1.0, 1.0);
  return std::acos(cosine) * 180.0 / kPi >= config_.triangulation_parallax_deg;
}

double KeyframeVslam::tracked_parallax(const FrameData& frame,
                                       const TrackState& track,
                                       const Keyframe& reference) const {
  std::vector<double> angles;
  for (size_t feature = 0; feature < track.point_ids.size(); ++feature) {
    const int point = track.point_ids[feature];
    if (point < 0) continue;
    const auto observation =
        map_[point].observations.find(keyframe_index(reference.frame_id));
    if (observation == map_[point].observations.end()) continue;
    const Vec3 first =
        bearing_world(reference.pose,
                      reference.keypoints[observation->second].pt, intrinsics_);
    const Vec3 second =
        bearing_world(track.pose, frame.keypoints[feature].pt, intrinsics_);
    angles.push_back(std::acos(std::clamp(first.dot(second), -1.0, 1.0)) *
                     180.0 / kPi);
  }
  return median(std::move(angles));
}

int KeyframeVslam::keyframe_index(int frame_id) const {
  for (size_t i = 0; i < keyframes_.size(); ++i)
    if (keyframes_[i].frame_id == frame_id) return static_cast<int>(i);
  return -1;
}

bool KeyframeVslam::should_insert_keyframe(const FrameData& frame,
                                           const TrackState& track,
                                           std::string& reason,
                                           double& parallax) const {
  const Keyframe& last = keyframes_.back();
  const int gap = frame.id - last.frame_id;
  const double translation = (center(track.pose) - center(last.pose)).norm();
  const double rotation = rotation_distance_deg(track.pose, last.pose);
  parallax = tracked_parallax(frame, track, last);
  int visible_from_last = 0;
  const int last_index = static_cast<int>(keyframes_.size() - 1);
  for (const auto& point : map_)
    if (point.observations.count(last_index)) ++visible_from_last;
  const double tracking_ratio =
      visible_from_last ? static_cast<double>(track.inliers) / visible_from_last
                        : 0;
  if (gap < config_.min_keyframe_gap) {
    reason = "minimum keyframe gap";
    return false;
  }
  if (gap >= config_.max_keyframe_gap) {
    reason = "maximum keyframe gap";
    return true;
  }
  if (tracking_ratio < config_.keyframe_tracking_ratio) {
    reason = "map tracking ratio dropped";
    return true;
  }
  if (rotation >= config_.keyframe_rotation_deg) {
    reason = "new viewing direction";
    return true;
  }
  if (translation >= config_.keyframe_translation &&
      parallax >= config_.keyframe_parallax_deg) {
    reason = "translation and triangulation parallax";
    return true;
  }
  reason = "view is redundant for mapping";
  return false;
}

int KeyframeVslam::choose_reference(const FrameData& frame, const Pose& pose,
                                    double& selected_parallax,
                                    int& selected_matches) const {
  int best = -1;
  double best_score = -1;
  const int begin = std::max(
      0, static_cast<int>(keyframes_.size()) - config_.reference_search_window);
  for (int index = begin; index < static_cast<int>(keyframes_.size());
       ++index) {
    FrameData candidate;
    candidate.keypoints = keyframes_[index].keypoints;
    candidate.descriptors = keyframes_[index].descriptors;
    const auto matches = match_features(candidate, frame, config_);
    if (matches.size() < 8) continue;
    std::vector<double> angles;
    for (const auto& match : matches) {
      const Vec3 a = bearing_world(
          keyframes_[index].pose,
          keyframes_[index].keypoints[match.queryIdx].pt, intrinsics_);
      const Vec3 b =
          bearing_world(pose, frame.keypoints[match.trainIdx].pt, intrinsics_);
      angles.push_back(std::acos(std::clamp(a.dot(b), -1.0, 1.0)) * 180.0 /
                       kPi);
    }
    const double view_parallax = median(std::move(angles));
    const double baseline =
        (center(pose) - center(keyframes_[index].pose)).norm();
    const double score = matches.size() * std::max(.1, view_parallax) *
                         std::min(2.0, baseline + .2);
    if (score > best_score) {
      best_score = score;
      best = index;
      selected_parallax = view_parallax;
      selected_matches = static_cast<int>(matches.size());
    }
  }
  return best;
}

int KeyframeVslam::expand_map(const FrameData& frame, const TrackState& track,
                              int reference_index) {
  Keyframe& reference = keyframes_[reference_index];
  Keyframe current = make_keyframe(frame, track.pose);
  current.point_ids = track.point_ids;
  const int current_index = static_cast<int>(keyframes_.size());
  for (size_t feature = 0; feature < current.point_ids.size(); ++feature)
    if (current.point_ids[feature] >= 0)
      map_[current.point_ids[feature]].observations[current_index] =
          static_cast<int>(feature);
  FrameData reference_frame;
  reference_frame.keypoints = reference.keypoints;
  reference_frame.descriptors = reference.descriptors;
  const auto matches = match_features(reference_frame, frame, config_);
  int added = 0;
  for (const auto& match : matches) {
    int& old_point = reference.point_ids[match.queryIdx];
    int& new_point = current.point_ids[match.trainIdx];
    if (old_point >= 0 && new_point < 0) {
      new_point = old_point;
      map_[old_point].observations[current_index] = match.trainIdx;
      continue;
    }
    if (old_point < 0 && new_point >= 0) {
      old_point = new_point;
      map_[new_point].observations[reference_index] = match.queryIdx;
      continue;
    }
    if (old_point >= 0 || new_point >= 0) continue;
    Vec3 point;
    if (!valid_triangulation(reference.pose, current.pose,
                             reference.keypoints[match.queryIdx].pt,
                             current.keypoints[match.trainIdx].pt, point))
      continue;
    MapPoint map_point;
    map_point.id = next_map_id_++;
    map_point.xyz = point;
    map_point.descriptor = current.descriptors.row(match.trainIdx).clone();
    map_point.observations[reference_index] = match.queryIdx;
    map_point.observations[current_index] = match.trainIdx;
    old_point = new_point = map_point.id;
    map_.push_back(std::move(map_point));
    ++added;
  }
  keyframes_.push_back(std::move(current));
  std::vector<unsigned char> refreshed(map_.size(), 0);
  for (int point_id : keyframes_.back().point_ids)
    if (point_id >= 0 && point_id < static_cast<int>(map_.size()) &&
        !refreshed[point_id]) {
      update_map_descriptor(point_id);
      refreshed[point_id] = 1;
    }
  return added;
}

void KeyframeVslam::update_map_descriptor(int point_id) {
  std::vector<cv::Mat> candidates;
  for (const auto& observation : map_[point_id].observations) {
    if (observation.first < 0 ||
        observation.first >= static_cast<int>(keyframes_.size()))
      continue;
    const auto& descriptors = keyframes_[observation.first].descriptors;
    if (observation.second >= 0 && observation.second < descriptors.rows)
      candidates.push_back(descriptors.row(observation.second));
  }
  if (candidates.empty()) return;
  size_t best = 0;
  double best_cost = std::numeric_limits<double>::infinity();
  for (size_t i = 0; i < candidates.size(); ++i) {
    double cost = 0;
    for (size_t j = 0; j < candidates.size(); ++j)
      cost += cv::norm(candidates[i], candidates[j], cv::NORM_HAMMING);
    if (cost < best_cost) {
      best_cost = cost;
      best = i;
    }
  }
  map_[point_id].descriptor = candidates[best].clone();
}
