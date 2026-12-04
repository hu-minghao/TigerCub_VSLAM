#include "extras/vslam_keyframe_localization/loop_bow.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>

#ifdef KEYFRAME_WITH_FBOW
#include <fbow/fbow.h>
#endif

namespace keyframe {
namespace {
uint32_t RotateRight(uint32_t value, int count) {
  return (value >> count) | (value << (32 - count));
}

}  // namespace

std::string LoopVocabularySha256(const std::filesystem::path& path) {
  static constexpr std::array<uint32_t, 64> kRound = {
      0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1,
      0x923f82a4, 0xab1c5ed5, 0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3,
      0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786,
      0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
      0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147,
      0x06ca6351, 0x14292967, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13,
      0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85, 0xa2bfe8a1, 0xa81a664b,
      0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
      0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a,
      0x5b9cca4f, 0x682e6ff3, 0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208,
      0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2};
  std::ifstream input(path, std::ios::binary);
  if (!input)
    throw std::runtime_error("Cannot read loop vocabulary: " + path.string());
  std::vector<unsigned char> bytes((std::istreambuf_iterator<char>(input)), {});
  const uint64_t bit_count = static_cast<uint64_t>(bytes.size()) * 8;
  bytes.push_back(0x80);
  while (bytes.size() % 64 != 56) bytes.push_back(0);
  for (int shift = 56; shift >= 0; shift -= 8)
    bytes.push_back(static_cast<unsigned char>(bit_count >> shift));

  std::array<uint32_t, 8> state = {0x6a09e667, 0xbb67ae85, 0x3c6ef372,
                                   0xa54ff53a, 0x510e527f, 0x9b05688c,
                                   0x1f83d9ab, 0x5be0cd19};
  for (size_t block = 0; block < bytes.size(); block += 64) {
    std::array<uint32_t, 64> words{};
    for (int i = 0; i < 16; ++i) {
      const size_t offset = block + static_cast<size_t>(i) * 4;
      words[i] = (static_cast<uint32_t>(bytes[offset]) << 24) |
                 (static_cast<uint32_t>(bytes[offset + 1]) << 16) |
                 (static_cast<uint32_t>(bytes[offset + 2]) << 8) |
                 bytes[offset + 3];
    }
    for (int i = 16; i < 64; ++i) {
      const uint32_t s0 = RotateRight(words[i - 15], 7) ^
                          RotateRight(words[i - 15], 18) ^ (words[i - 15] >> 3);
      const uint32_t s1 = RotateRight(words[i - 2], 17) ^
                          RotateRight(words[i - 2], 19) ^ (words[i - 2] >> 10);
      words[i] = words[i - 16] + s0 + words[i - 7] + s1;
    }
    auto work = state;
    for (int i = 0; i < 64; ++i) {
      const uint32_t sum1 = RotateRight(work[4], 6) ^ RotateRight(work[4], 11) ^
                            RotateRight(work[4], 25);
      const uint32_t choice = (work[4] & work[5]) ^ (~work[4] & work[6]);
      const uint32_t t1 = work[7] + sum1 + choice + kRound[i] + words[i];
      const uint32_t sum0 = RotateRight(work[0], 2) ^ RotateRight(work[0], 13) ^
                            RotateRight(work[0], 22);
      const uint32_t majority =
          (work[0] & work[1]) ^ (work[0] & work[2]) ^ (work[1] & work[2]);
      const uint32_t t2 = sum0 + majority;
      for (int j = 7; j > 0; --j) work[j] = work[j - 1];
      work[4] += t1;
      work[0] = t1 + t2;
    }
    for (size_t i = 0; i < state.size(); ++i) state[i] += work[i];
  }
  std::ostringstream digest;
  digest << std::hex << std::setfill('0');
  for (uint32_t word : state) digest << std::setw(8) << word;
  return digest.str();
}

#ifdef KEYFRAME_WITH_FBOW
namespace {
constexpr size_t kSerializedFbowHeaderBytes = 128;
constexpr uint64_t kFbowMagic = 0x0353cefc;

uint32_t ReadLittleEndian32(const unsigned char* bytes) {
  return static_cast<uint32_t>(bytes[0]) |
         (static_cast<uint32_t>(bytes[1]) << 8) |
         (static_cast<uint32_t>(bytes[2]) << 16) |
         (static_cast<uint32_t>(bytes[3]) << 24);
}

uint64_t ReadLittleEndian64(const unsigned char* bytes) {
  return static_cast<uint64_t>(ReadLittleEndian32(bytes)) |
         (static_cast<uint64_t>(ReadLittleEndian32(bytes + 4)) << 32);
}

void ValidateSerializedVocabulary(const std::filesystem::path& path) {
  std::error_code error;
  const uintmax_t file_bytes = std::filesystem::file_size(path, error);
  if (error || file_bytes < kSerializedFbowHeaderBytes) {
    throw std::runtime_error("FBoW vocabulary is truncated: " + path.string());
  }

  std::ifstream input(path, std::ios::binary);
  std::array<unsigned char, kSerializedFbowHeaderBytes> header{};
  input.read(reinterpret_cast<char*>(header.data()), header.size());
  if (!input || ReadLittleEndian64(header.data()) != kFbowMagic) {
    throw std::runtime_error("FBoW vocabulary header is invalid: " +
                             path.string());
  }

  // FBoW 0.0.1 serializes its 120-byte params structure after the 8-byte magic.
  const uint32_t alignment = ReadLittleEndian32(header.data() + 60);
  const uint32_t block_count = ReadLittleEndian32(header.data() + 64);
  const uint64_t descriptor_bytes = ReadLittleEndian64(header.data() + 72);
  const uint64_t block_bytes = ReadLittleEndian64(header.data() + 80);
  const uint64_t feature_offset = ReadLittleEndian64(header.data() + 88);
  const uint64_t child_offset = ReadLittleEndian64(header.data() + 96);
  const uint64_t payload_bytes = ReadLittleEndian64(header.data() + 104);
  const uint32_t descriptor_type = ReadLittleEndian32(header.data() + 112);
  const uint32_t descriptor_size = ReadLittleEndian32(header.data() + 116);
  const uint32_t branching_factor = ReadLittleEndian32(header.data() + 120);

  if (alignment == 0 || alignment > 4096 ||
      (alignment & (alignment - 1)) != 0 || block_count == 0 ||
      descriptor_bytes == 0 || block_bytes == 0 ||
      feature_offset >= block_bytes || child_offset >= block_bytes ||
      payload_bytes == 0 || branching_factor == 0 ||
      descriptor_type != CV_8UC1 || descriptor_size != 32) {
    throw std::runtime_error("FBoW vocabulary metadata is invalid: " +
                             path.string());
  }
  if (block_bytes > std::numeric_limits<uint64_t>::max() / block_count ||
      block_bytes * block_count != payload_bytes ||
      payload_bytes != file_bytes - kSerializedFbowHeaderBytes) {
    throw std::runtime_error(
        "FBoW vocabulary payload is truncated or invalid: " + path.string());
  }
}
}  // namespace
#endif

namespace detail {
void ValidateLoopWords(const LoopWords& words) {
  for (const auto& entry : words) {
    if (!std::isfinite(entry.second) || entry.second < 0.0F) {
      throw std::invalid_argument(
          "BoW word weights must be finite and nonnegative");
    }
  }
}
}  // namespace detail

struct LoopVocabulary::Impl {
#ifdef KEYFRAME_WITH_FBOW
  fbow::Vocabulary vocabulary;
#endif
};

LoopVocabulary::LoopVocabulary(const std::filesystem::path& path)
    : impl_(std::make_unique<Impl>()) {
#ifndef KEYFRAME_WITH_FBOW
  (void)path;
  throw std::runtime_error(
      "FBoW support is unavailable; rebuild with the optional fbow package");
#else
  if (path.empty() || !std::filesystem::is_regular_file(path)) {
    throw std::runtime_error("FBoW vocabulary file does not exist: " +
                             path.string());
  }
  ValidateSerializedVocabulary(path);
  try {
    impl_->vocabulary.readFromFile(path.string());
  } catch (const std::exception& error) {
    throw std::runtime_error("Could not read FBoW vocabulary " + path.string() +
                             ": " + error.what());
  }
  if (!impl_->vocabulary.isValid()) {
    throw std::runtime_error("FBoW vocabulary is invalid: " + path.string());
  }
  if (impl_->vocabulary.getDescType() != CV_8UC1 ||
      impl_->vocabulary.getDescSize() != 32) {
    throw std::runtime_error(
        "FBoW vocabulary must use CV_8UC1 descriptors with 32 bytes");
  }
#endif
}

LoopVocabulary::~LoopVocabulary() = default;

LoopWords LoopVocabulary::Transform(const cv::Mat& descriptors) {
  if (descriptors.empty()) return {};
  if (descriptors.type() != CV_8UC1 || descriptors.cols != 32) {
    throw std::invalid_argument(
        "ORB descriptors must be a CV_8UC1 matrix with 32 columns");
  }
#ifndef KEYFRAME_WITH_FBOW
  throw std::runtime_error("FBoW support is unavailable");
#else
  const fbow::BoWVector transformed = impl_->vocabulary.transform(descriptors);
  LoopWords words;
  for (const auto& entry : transformed) {
    const float weight = static_cast<float>(entry.second);
    if (!std::isfinite(weight) || weight < 0.0F) {
      throw std::runtime_error(
          "FBoW produced a non-finite or negative word weight");
    }
    if (weight > 0.0F) words.emplace(entry.first, weight);
  }
  return words;
#endif
}

double LoopVocabulary::Score(const LoopWords& first, const LoopWords& second) {
  detail::ValidateLoopWords(first);
  detail::ValidateLoopWords(second);
#ifdef KEYFRAME_WITH_FBOW
  fbow::BoWVector native_first;
  fbow::BoWVector native_second;
  for (const auto& entry : first) {
    float weight = entry.second;
    native_first[entry.first] = weight;
  }
  for (const auto& entry : second) {
    float weight = entry.second;
    native_second[entry.first] = weight;
  }
  const double score = fbow::BoWVector::score(native_first, native_second);
#else
  double dot = 0.0;
  auto first_item = first.begin();
  auto second_item = second.begin();
  while (first_item != first.end() && second_item != second.end()) {
    if (first_item->first < second_item->first) {
      ++first_item;
    } else if (second_item->first < first_item->first) {
      ++second_item;
    } else {
      dot += static_cast<double>(first_item->second) * second_item->second;
      ++first_item;
      ++second_item;
    }
  }
  const double score = 1.0 - std::sqrt(std::max(0.0, 1.0 - dot));
#endif
  if (!std::isfinite(score)) {
    throw std::invalid_argument("BoW score must be finite");
  }
  return score;
}

const char* LoopVocabulary::Version() {
  return Available() ? "FBoW 0.0.1" : "unavailable";
}

bool LoopVocabulary::Available() {
#ifdef KEYFRAME_WITH_FBOW
  return true;
#else
  return false;
#endif
}

}  // namespace keyframe
