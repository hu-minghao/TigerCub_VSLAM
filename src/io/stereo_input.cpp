#include "tiger_vslam/stereo_input.h"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <charconv>
#include <cmath>
#include <fstream>
#include <limits>
#include <opencv2/imgcodecs.hpp>
#include <set>
#include <stdexcept>
#include <utility>

namespace keyframe {
namespace {
CameraCalibration ReadCamera(const YAML::Node& node) {
  const auto resolution = node["resolution"].as<std::vector<int>>();
  if (resolution.size() != 2)
    throw std::invalid_argument("Camera resolution needs width and height");
  const auto name = node["model"].as<std::string>();
  CameraProjection projection;
  if (name == "pinhole")
    projection = CameraProjection::kPinhole;
  else if (name == "radtan")
    projection = CameraProjection::kRadTan;
  else if (name == "equidistant" || name == "kb4")
    projection = CameraProjection::kKannalaBrandt4;
  else
    throw std::invalid_argument("Unsupported camera model: " + name);
  const auto distortion = node["distortion"];
  return {projection, resolution[0], resolution[1],
          node["intrinsics"].as<std::vector<double>>(),
          distortion ? distortion.as<std::vector<double>>()
                     : std::vector<double>{}};
}

Eigen::Matrix4d ReadTransform(const YAML::Node& node) {
  if (!node.IsSequence() || (node.size() != 4 && node.size() != 16))
    throw std::invalid_argument("Camera extrinsic must be a 4x4 matrix");
  Eigen::Matrix4d transform;
  if (node.size() == 16) {
    for (size_t i = 0; i < 16; ++i)
      transform(i / 4, i % 4) = node[i].as<double>();
    return transform;
  }
  for (size_t row = 0; row < 4; ++row) {
    const auto values = node[row];
    if (!values.IsSequence() || values.size() != 4)
      throw std::invalid_argument(
          "Camera extrinsic must have four values per row");
    for (size_t column = 0; column < 4; ++column)
      transform(row, column) = values[column].as<double>();
  }
  return transform;
}

bool IsImage(const std::filesystem::path& file) {
  const auto extension = file.extension().string();
  return extension == ".png" || extension == ".jpg" || extension == ".jpeg" ||
         extension == ".bmp" || extension == ".tif" || extension == ".tiff" ||
         extension == ".pgm";
}

std::set<std::string> ReadDirectory(const std::filesystem::path& directory) {
  std::set<std::string> names;
  if (directory.empty())
    throw std::invalid_argument("Both stereo image directories are required");
  for (const auto& entry : std::filesystem::directory_iterator(directory))
    if (entry.is_regular_file() && IsImage(entry.path()))
      names.insert(entry.path().filename().string());
  return names;
}

struct FrameIndex {
  std::vector<int64_t> timestamps;
  std::vector<std::string> names;
};

FrameIndex ReadIndex(const StereoFolderInput& input) {
  const auto left = ReadDirectory(input.left);
  const auto right = ReadDirectory(input.right);
  FrameIndex result;
  if (!input.timestamps.empty()) {
    if (input.fps != 0)
      throw std::invalid_argument("Choose either --timestamps or --fps");
    std::ifstream stream(input.timestamps);
    if (!stream)
      throw std::runtime_error("Cannot read timestamps: " +
                               input.timestamps.string());
    std::set<std::string> seen;
    for (std::string line; std::getline(stream, line);) {
      if (!line.empty() && line.back() == '\r') line.pop_back();
      if (line.empty() || line.front() == '#' ||
          line == "timestamp_ns,filename")
        continue;
      const auto comma = line.find(',');
      if (comma == std::string::npos)
        throw std::runtime_error("Expected timestamp_ns,filename row");
      int64_t timestamp = 0;
      const char* end = line.data() + comma;
      const auto parsed = std::from_chars(line.data(), end, timestamp);
      const auto name = line.substr(comma + 1);
      if (parsed.ec != std::errc() || parsed.ptr != end || !left.count(name) ||
          !right.count(name) || !seen.insert(name).second)
        throw std::runtime_error("Invalid or unpaired stereo index row: " +
                                 line);
      result.timestamps.push_back(timestamp);
      result.names.push_back(name);
    }
    return result;
  }
  if (left.empty() || left != right)
    throw std::runtime_error("Stereo folders need identical image filenames");
  if (!std::isfinite(input.fps) || input.fps <= 0)
    throw std::invalid_argument(
        "Stereo folders require --timestamps or positive --fps");
  for (const auto& name : left) {
    const long double timestamp = 1e9L * result.names.size() / input.fps;
    if (timestamp >= std::numeric_limits<int64_t>::max())
      throw std::invalid_argument("Generated stereo timestamps overflow");
    result.timestamps.push_back(static_cast<int64_t>(std::llround(timestamp)));
    result.names.push_back(name);
  }
  return result;
}
}  // namespace

StereoRigCalibration LoadStereoCalibration(const std::filesystem::path& path) {
  const auto yaml = YAML::LoadFile(path.string());
  if (yaml["version"].as<int>() != 1)
    throw std::invalid_argument("Unsupported stereo calibration version");
  const auto left = ReadCamera(yaml["cam0"]);
  const auto right = ReadCamera(yaml["cam1"]);
  const auto body_from_left = ReadTransform(yaml["T_body_from_cam0"]);
  const auto body_from_right = ReadTransform(yaml["T_body_from_cam1"]);
  const auto mode = yaml["image_mode"].as<std::string>("auto");
  const bool fisheye = left.projection == CameraProjection::kKannalaBrandt4 ||
                       right.projection == CameraProjection::kKannalaBrandt4;
  if (mode != "raw" && mode != "rectified" && mode != "auto")
    throw std::invalid_argument("image_mode must be auto, raw or rectified");
  return {left, right, body_from_left, body_from_right,
          mode == "raw" || (mode == "auto" && fisheye)
              ? StereoImageMode::kRawModel
              : StereoImageMode::kRectified};
}

StereoSequence OpenStereoFolders(const StereoFolderInput& input,
                                 const StereoRigCalibration& calibration) {
  auto index = ReadIndex(input);
  return StereoSequence(
      calibration, std::move(index.timestamps),
      [left = input.left, right = input.right,
       names = std::move(index.names)](int index) {
        const auto& name = names.at(index);
        return StereoImages{
            cv::imread((left / name).string(), cv::IMREAD_UNCHANGED),
            cv::imread((right / name).string(), cv::IMREAD_UNCHANGED)};
      });
}
}  // namespace keyframe
