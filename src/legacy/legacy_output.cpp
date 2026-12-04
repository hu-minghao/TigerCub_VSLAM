#include "extras/vslam_keyframe_localization/legacy.h"

cv::Mat KeyframeVslam::annotate(const FrameData& frame,
                                const FrameRecord& record,
                                const std::vector<int>& accepted) const {
  cv::Mat image = frame.image.empty()
                      ? cv::Mat(intrinsics_.height, intrinsics_.width, CV_8UC3,
                                cv::Scalar(28, 31, 38))
                      : frame.image.clone();
  if (image.channels() == 1) cv::cvtColor(image, image, cv::COLOR_GRAY2BGR);
  std::vector<unsigned char> used(frame.keypoints.size(), 0);
  for (int index : accepted)
    if (index >= 0 && index < static_cast<int>(used.size())) used[index] = 1;
  for (size_t i = 0; i < frame.keypoints.size(); ++i)
    cv::circle(image, frame.keypoints[i].pt, used[i] ? 4 : 2,
               used[i] ? cv::Scalar(60, 230, 80) : cv::Scalar(90, 90, 220),
               used[i] ? 2 : 1, cv::LINE_AA);
  const cv::Scalar type_color =
      record.keyframe ? cv::Scalar(20, 220, 255) : cv::Scalar(230, 180, 60);
  cv::rectangle(image, {0, 0}, {image.cols, 64}, cv::Scalar(20, 20, 25),
                cv::FILLED);
  cv::putText(image,
              "Frame " + std::to_string(frame.id) +
                  (record.keyframe ? "  KEYFRAME" : "  NORMAL"),
              {14, 25}, cv::FONT_HERSHEY_SIMPLEX, .65, type_color, 2,
              cv::LINE_AA);
  cv::putText(image,
              "tracked " + std::to_string(record.inliers) + "  map " +
                  std::to_string(record.map_size) + "  new " +
                  std::to_string(record.new_points) + "  rmse " +
                  number(record.pnp_rmse, 3) + " px",
              {14, 51}, cv::FONT_HERSHEY_SIMPLEX, .52,
              cv::Scalar(235, 235, 235), 1, cv::LINE_AA);
  return image;
}

std::string KeyframeVslam::number(double value, int precision) {
  std::ostringstream out;
  out << std::fixed << std::setprecision(precision) << value;
  return out.str();
}

void KeyframeVslam::write_outputs() const {
  fs::create_directories(output_);
  {
    std::ofstream out(output_ / "frames.csv");
    out << "frame_id,timestamp,type,pose_valid,cx,cy,cz,qx,qy,qz,qw,tracked,"
           "inliers,pnp_rmse,reference_keyframe,new_points,map_size,ba_"
           "window,ba_before,ba_after,status,keyframe_reason\n"
        << std::fixed << std::setprecision(9);
    for (const auto& record : records_) {
      const Vec3 position = center(record.pose);
      const Eigen::Quaterniond q(record.pose.R.transpose());
      out << record.frame_id << ',' << record.stamp << ','
          << (record.keyframe ? "keyframe" : "normal") << ','
          << record.pose_valid << ',' << position.x() << ',' << position.y()
          << ',' << position.z() << ',' << q.x() << ',' << q.y() << ',' << q.z()
          << ',' << q.w() << ',' << record.tracked << ',' << record.inliers
          << ',' << record.pnp_rmse << ',' << record.reference_keyframe << ','
          << record.new_points << ',' << record.map_size << ','
          << record.ba_window << ',' << record.ba_before << ','
          << record.ba_after << ',' << record.status << ','
          << record.keyframe_reason << '\n';
    }
  }
  {
    std::ofstream out(output_ / "keyframes.csv");
    out << "keyframe_index,frame_id,timestamp,cx,cy,cz,qx,qy,qz,qw,observed_"
           "map_points\n"
        << std::fixed << std::setprecision(9);
    for (size_t i = 0; i < keyframes_.size(); ++i) {
      const Vec3 position = center(keyframes_[i].pose);
      const Eigen::Quaterniond q(keyframes_[i].pose.R.transpose());
      const int observed = std::count_if(keyframes_[i].point_ids.begin(),
                                         keyframes_[i].point_ids.end(),
                                         [](int point) { return point >= 0; });
      out << i << ',' << keyframes_[i].frame_id << ',' << keyframes_[i].stamp
          << ',' << position.x() << ',' << position.y() << ',' << position.z()
          << ',' << q.x() << ',' << q.y() << ',' << q.z() << ',' << q.w() << ','
          << observed << '\n';
    }
  }
  {
    std::ofstream out(output_ / "map_points.csv");
    out << "point_id,x,y,z,observations\n"
        << std::fixed << std::setprecision(9);
    for (const auto& point : map_)
      out << point.id << ',' << point.xyz.x() << ',' << point.xyz.y() << ','
          << point.xyz.z() << ',' << point.observations.size() << '\n';
  }
  {
    std::ofstream out(output_ / "observations.csv");
    out << "point_id,keyframe_index,frame_id,feature_index,u,v\n"
        << std::fixed << std::setprecision(6);
    for (const auto& point : map_)
      for (const auto& observation : point.observations) {
        const auto& keyframe = keyframes_[observation.first];
        const auto pixel = keyframe.keypoints[observation.second].pt;
        out << point.id << ',' << observation.first << ',' << keyframe.frame_id
            << ',' << observation.second << ',' << pixel.x << ',' << pixel.y
            << '\n';
      }
  }
  {
    std::ofstream out(output_ / "trajectory_and_map.ply");
    int valid_frames = 0;
    for (const auto& record : records_)
      if (record.pose_valid) ++valid_frames;
    out << "ply\nformat ascii 1.0\nelement vertex "
        << map_.size() + valid_frames
        << "\nproperty float x\nproperty float y\nproperty float z\nproperty "
           "uchar red\nproperty uchar green\nproperty uchar "
           "blue\nend_header\n";
    for (const auto& point : map_)
      out << point.xyz.transpose() << " 255 190 50\n";
    for (const auto& record : records_)
      if (record.pose_valid) {
        const Vec3 position = center(record.pose);
        out << position.transpose()
            << (record.keyframe ? " 30 230 255\n" : " 100 160 255\n");
      }
  }
  if (!last_result_.debug_image.empty())
    cv::imwrite(
        (output_ / ("debug_frame_" +
                    std::to_string(last_result_.record.frame_id) + ".png"))
            .string(),
        last_result_.debug_image);
}
