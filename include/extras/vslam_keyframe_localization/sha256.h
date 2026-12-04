#ifndef VSLAM_KEYFRAME_SHA256_H_
#define VSLAM_KEYFRAME_SHA256_H_
#include <filesystem>
#include <string>
namespace keyframe {
std::string Sha256Bytes(const std::string& bytes);
std::string Sha256File(const std::filesystem::path& path);
}  // namespace keyframe
#endif
