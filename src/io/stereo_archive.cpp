#include "extras/vslam_keyframe_localization/stereo_archive.h"

#include <cmath>
#include <fstream>
#include <stdexcept>
#include <type_traits>

namespace keyframe {
namespace {
template <class T>
void Write(std::ostream& out, const T& value) {
  static_assert(std::is_arithmetic<T>::value, "Write individual scalar fields");
  out.write(reinterpret_cast<const char*>(&value), sizeof(T));
}
template <class T>
T Read(std::istream& in) {
  T value;
  if (!in.read(reinterpret_cast<char*>(&value), sizeof(T)))
    throw std::runtime_error("Truncated stereo archive");
  return value;
}
void WritePose(std::ostream& out, const CameraPose& pose) {
  for (int r = 0; r < 3; ++r)
    for (int c = 0; c < 3; ++c) Write(out, pose.rotation(r, c));
  for (int r = 0; r < 3; ++r) Write(out, pose.translation[r]);
}
CameraPose ReadPose(std::istream& in) {
  CameraPose pose;
  for (int r = 0; r < 3; ++r)
    for (int c = 0; c < 3; ++c) pose.rotation(r, c) = Read<double>(in);
  for (int r = 0; r < 3; ++r) pose.translation[r] = Read<double>(in);
  if (!pose.rotation.allFinite() || !pose.translation.allFinite() ||
      (pose.rotation.transpose() * pose.rotation - Matrix3::Identity()).norm() >
          1e-6)
    throw std::runtime_error("Invalid archived pose");
  return pose;
}
uint64_t Count(std::istream& in, uint64_t limit) {
  const auto count = Read<uint64_t>(in);
  if (count > limit) throw std::runtime_error("Invalid stereo archive size");
  return count;
}
}  // namespace
void SaveStereoArchive(const std::filesystem::path& path,
                       const std::vector<StereoFrame>& frames,
                       const std::vector<Landmark>& points) {
  std::ofstream out(path, std::ios::binary);
  if (!out) throw std::runtime_error("Cannot write stereo archive");
  Write(out, uint64_t{0x53544552454f3032});
  Write(out, uint64_t{frames.size()});
  Write(out, uint64_t{points.size()});
  for (const auto& point : points)
    for (int j = 0; j < 3; ++j) Write(out, point.position[j]);
  for (const auto& frame : frames) {
    Write(out, frame.timestamp);
    Write(out, static_cast<int32_t>(frame.keyframe));
    Write(out, static_cast<int32_t>(frame.anchor));
    Write(out, static_cast<int32_t>(frame.status == "relocalized"));
    WritePose(out, frame.pose);
    WritePose(out, frame.from_anchor);
    Write(out, uint64_t{frame.observations.size()});
    for (const auto& feature : frame.observations) {
      Write(out, static_cast<int32_t>(feature.point));
      Write(out, feature.pixel.x);
      Write(out, feature.pixel.y);
      Write(out, feature.right);
      Write(out, feature.right_y);
      Write(out, feature.weight);
    }
  }
  if (!out) throw std::runtime_error("Failed writing stereo archive");
}
StereoArchive LoadStereoArchive(const std::filesystem::path& path) {
  std::ifstream in(path, std::ios::binary);
  const auto version = Read<uint64_t>(in);
  if (!in || (version != 0x53544552454f3031 && version != 0x53544552454f3032))
    throw std::runtime_error("Invalid stereo archive version");
  const auto count = Count(in, 1000000), point_count = Count(in, 10000000);
  StereoArchive result;
  result.points.resize(point_count);
  for (auto& point : result.points) {
    for (int j = 0; j < 3; ++j) point.position[j] = Read<double>(in);
    if (!point.position.allFinite())
      throw std::runtime_error("Nonfinite archived point");
  }
  result.frames.resize(count);
  for (size_t i = 0; i < count; ++i) {
    auto& frame = result.frames[i];
    frame.id = static_cast<int>(i);
    frame.timestamp = Read<int64_t>(in);
    frame.keyframe = Read<int32_t>(in) != 0;
    frame.anchor = Read<int32_t>(in);
    const bool recovered = Read<int32_t>(in) != 0;
    frame.status = i == 0 ? "stereo_initialized"
                          : (recovered ? "relocalized" : "tracking");
    if (frame.anchor < 0 || frame.anchor > frame.id ||
        (i && frame.timestamp <= result.frames[i - 1].timestamp))
      throw std::runtime_error("Invalid archived frame");
    frame.pose = ReadPose(in);
    frame.from_anchor = ReadPose(in);
    const auto observations = Count(in, 10000);
    frame.observations.resize(observations);
    for (auto& feature : frame.observations) {
      feature.point = Read<int32_t>(in);
      feature.pixel.x = Read<float>(in);
      feature.pixel.y = Read<float>(in);
      feature.right = Read<float>(in);
      feature.right_y = Read<float>(in);
      if (version == 0x53544552454f3032) feature.weight = Read<float>(in);
      if (feature.point < 0 ||
          static_cast<size_t>(feature.point) >= point_count ||
          !std::isfinite(feature.pixel.x) || !std::isfinite(feature.pixel.y) ||
          !std::isfinite(feature.right) || !std::isfinite(feature.right_y) ||
          !std::isfinite(feature.weight) || feature.weight <= 0)
        throw std::runtime_error("Invalid archived observation");
    }
    if (frame.keyframe) result.keyframes.push_back(frame.id);
  }
  if (!count || result.keyframes.empty() || result.keyframes.front() != 0)
    throw std::runtime_error("Empty stereo archive");
  return result;
}
}  // namespace keyframe
