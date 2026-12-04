#include "extras/vslam_keyframe_localization/sha256.h"

#include <array>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iterator>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <vector>
namespace keyframe {
namespace {
uint32_t RotateRight(uint32_t value, int count) {
  return (value >> count) | (value << (32 - count));
}

}  // namespace

std::string Sha256Bytes(const std::string& input_bytes) {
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
  std::vector<unsigned char> bytes(input_bytes.begin(), input_bytes.end());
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
  digest.imbue(std::locale::classic());
  digest << std::hex << std::setfill('0');
  for (uint32_t word : state) digest << std::setw(8) << word;
  return digest.str();
}

std::string Sha256File(const std::filesystem::path& path) {
  std::ifstream input(path, std::ios::binary);
  if (!input)
    throw std::runtime_error("Cannot read loop vocabulary: " + path.string());
  return Sha256Bytes(std::string((std::istreambuf_iterator<char>(input)), {}));
}
}  // namespace keyframe
