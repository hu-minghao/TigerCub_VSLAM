#include "extras/vslam_keyframe_localization/legacy.h"

cv::Mat synthetic_descriptor(int id) {
  cv::Mat descriptor(1, 32, CV_8U);
  unsigned value = 0x9e3779b9u ^ static_cast<unsigned>(id * 2654435761u);
  for (int i = 0; i < 32; ++i) {
    value ^= value << 13;
    value ^= value >> 17;
    value ^= value << 5;
    descriptor.at<unsigned char>(0, i) =
        static_cast<unsigned char>(value & 255u);
  }
  return descriptor;
}

std::vector<FrameData> load_offline_frames(const fs::path& input) {
  std::vector<FrameData> frames;
  for (int id = 0;; ++id) {
    const fs::path feature_file =
        input / "images" / ("camera_" + std::to_string(id) + "_features.txt");
    const fs::path image_file =
        input / "images" / ("camera_" + std::to_string(id) + ".png");
    if (!fs::exists(feature_file) || !fs::exists(image_file)) break;
    FrameData frame;
    frame.id = id;
    frame.stamp = id;
    frame.image = cv::imread(image_file.string(), cv::IMREAD_COLOR);
    if (frame.image.empty())
      throw std::runtime_error("Cannot load " + image_file.string());
    std::ifstream in(feature_file);
    std::string line;
    std::vector<cv::Mat> descriptors;
    while (std::getline(in, line)) {
      if (line.empty() || line.front() == '#') continue;
      std::istringstream row(line);
      int label;
      double u, v, depth;
      if (!(row >> label >> u >> v >> depth))
        throw std::runtime_error("Bad feature row in " + feature_file.string());
      frame.keypoints.emplace_back(
          cv::Point2f(static_cast<float>(u), static_cast<float>(v)), 7.f);
      frame.labels.push_back(label);
      descriptors.push_back(synthetic_descriptor(label));
    }
    if (frame.keypoints.size() < 8)
      throw std::runtime_error("Frame has fewer than eight features");
    cv::vconcat(descriptors, frame.descriptors);
    frames.push_back(std::move(frame));
  }
  if (frames.size() < 2)
    throw std::runtime_error("At least two offline frames are required");
  return frames;
}

std::vector<cv::DMatch> match_features(const FrameData& first,
                                       const FrameData& second,
                                       const Config& config) {
  std::vector<cv::DMatch> matches;
  if (!first.labels.empty() && !second.labels.empty()) {
    std::unordered_map<int, int> index;
    for (size_t i = 0; i < second.labels.size(); ++i)
      index[second.labels[i]] = static_cast<int>(i);
    for (size_t i = 0; i < first.labels.size(); ++i) {
      const auto found = index.find(first.labels[i]);
      if (found != index.end())
        matches.emplace_back(static_cast<int>(i), found->second, 0.f);
    }
    return matches;
  }
  if (first.descriptors.empty() || second.descriptors.empty()) return matches;
  cv::BFMatcher matcher(cv::NORM_HAMMING);
  std::vector<std::vector<cv::DMatch>> forward;
  std::vector<cv::DMatch> reverse;
  matcher.knnMatch(first.descriptors, second.descriptors, forward, 2);
  matcher.match(second.descriptors, first.descriptors, reverse);
  for (const auto& candidates : forward) {
    if (candidates.empty()) continue;
    const auto& match = candidates.front();
    const bool ratio_ok =
        candidates.size() == 1 ||
        match.distance < config.descriptor_ratio * candidates[1].distance;
    const bool mutual = match.trainIdx >= 0 &&
                        match.trainIdx < static_cast<int>(reverse.size()) &&
                        reverse[match.trainIdx].trainIdx == match.queryIdx;
    if (ratio_ok && mutual && match.distance <= config.max_descriptor_distance)
      matches.push_back(match);
  }
  return matches;
}
