#include "tiger_vslam/raw_stereo_input.h"

#include <charconv>
#include <fstream>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <stdexcept>
#include <string>
#include <utility>
namespace keyframe {
std::vector<double> ReadRawExposures(const std::filesystem::path& path,
                                     const std::vector<int64_t>& timestamps) {
  if (!std::filesystem::exists(path)) return {};
  std::ifstream stream(path);
  std::string line;
  if (!stream || !std::getline(stream, line) || line != "# response: linear")
    throw std::runtime_error("Exposure metadata must declare linear response");
  std::vector<std::pair<int64_t, double>> rows;
  while (std::getline(stream, line)) {
    if (!line.empty() && line.back() == '\r') line.pop_back();
    if (line.empty() || line.front() == '#') continue;
    const auto comma = line.find(',');
    if (comma == std::string::npos)
      throw std::runtime_error("Invalid exposure row syntax");
    int64_t time = 0, exposure = 0;
    const auto a = std::from_chars(line.data(), line.data() + comma, time);
    const auto b = std::from_chars(line.data() + comma + 1,
                                   line.data() + line.size(), exposure);
    if (a.ec != std::errc() || a.ptr != line.data() + comma ||
        b.ec != std::errc() || b.ptr != line.data() + line.size() ||
        exposure <= 0 || (!rows.empty() && time <= rows.back().first))
      throw std::runtime_error("Exposure timestamps or duration invalid");
    rows.emplace_back(time, static_cast<double>(exposure) * 1e-9);
  }
  std::vector<double> result;
  result.reserve(timestamps.size());
  size_t row = 0;
  for (const int64_t timestamp : timestamps) {
    while (row < rows.size() && rows[row].first < timestamp) ++row;
    if (row == rows.size() || rows[row].first != timestamp)
      throw std::runtime_error("Missing exposure row for image timestamp");
    result.push_back(rows[row].second);
    ++row;
  }
  return result;
}
cv::Mat ReadRawImage(const std::filesystem::path& path, cv::Size size) {
  cv::Mat image = cv::imread(path.string(), cv::IMREAD_UNCHANGED);
  if (image.empty() || image.size() != size ||
      (image.type() != CV_8UC1 && image.type() != CV_16UC1))
    throw std::runtime_error("Missing, wrong-sized or unsupported raw image: " +
                             path.string());
  return NormalizeSensorImage(image, size);
}

cv::Mat NormalizeSensorImage(const cv::Mat& image, cv::Size size) {
  if (image.empty() || image.size() != size)
    throw std::runtime_error(
        "Missing stereo image or dimensions differ from calibration");
  if (image.type() == CV_8UC1) return image;
  if (image.type() == CV_8UC3 || image.type() == CV_8UC4) {
    cv::Mat gray;
    cv::cvtColor(
        image, gray,
        image.channels() == 3 ? cv::COLOR_BGR2GRAY : cv::COLOR_BGRA2GRAY);
    return gray;
  }
  if (image.type() != CV_16UC1)
    throw std::runtime_error("Unsupported stereo image format");
  cv::Mat result(size, CV_8UC1);
  for (int y = 0; y < size.height; ++y)
    for (int x = 0; x < size.width; ++x)
      result.at<unsigned char>(y, x) =
          static_cast<unsigned char>(image.at<uint16_t>(y, x) >> 8);
  return result;
}
}  // namespace keyframe
