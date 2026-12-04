#pragma once

#include <cstdint>
#include <filesystem>
#include <map>
#include <memory>
#include <opencv2/core.hpp>
#include <string>

namespace keyframe {

using LoopWords = std::map<uint32_t, float>;

std::string LoopVocabularySha256(const std::filesystem::path& path);

namespace detail {
void ValidateLoopWords(const LoopWords& words);
}  // namespace detail

class LoopVocabulary {
 public:
  explicit LoopVocabulary(const std::filesystem::path& path);
  ~LoopVocabulary();

  LoopVocabulary(const LoopVocabulary&) = delete;
  LoopVocabulary& operator=(const LoopVocabulary&) = delete;

  LoopWords Transform(const cv::Mat& descriptors);
  static double Score(const LoopWords& first, const LoopWords& second);
  static bool Available();
  static const char* Version();

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace keyframe
