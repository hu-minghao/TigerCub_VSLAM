#ifndef TIGER_VSLAM_RAW_STEREO_INPUT_H_
#define TIGER_VSLAM_RAW_STEREO_INPUT_H_
#include <cstdint>
#include <filesystem>
#include <opencv2/core.hpp>
#include <vector>
namespace keyframe {
std::vector<double> ReadRawExposures(const std::filesystem::path& path,
                                     const std::vector<int64_t>& timestamps);
cv::Mat NormalizeSensorImage(const cv::Mat& image, cv::Size size);
cv::Mat ReadRawImage(const std::filesystem::path& path, cv::Size size);
}  // namespace keyframe
#endif
