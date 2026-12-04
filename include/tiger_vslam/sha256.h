#ifndef TIGER_VSLAM_SHA256_H_
#define TIGER_VSLAM_SHA256_H_
#include <filesystem>
#include <string>
namespace keyframe {
std::string Sha256Bytes(const std::string& bytes);
std::string Sha256File(const std::filesystem::path& path);
}  // namespace keyframe
#endif
