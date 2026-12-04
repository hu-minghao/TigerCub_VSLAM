#ifndef VSLAM_EXTRAS_RUNTIME_RESOURCES_H_
#define VSLAM_EXTRAS_RUNTIME_RESOURCES_H_
#include <chrono>
#include <cstdint>

namespace keyframe {
struct ProcessResources {
  bool cpu_valid = false, memory_valid = false;
  double cpu_percent = 0, rss_mib = 0, peak_mib = 0;
};
// GUI-thread sampler, independent of processing snapshots and pause state.
class ProcessResourceSampler {
 public:
  ProcessResources Sample();

 private:
  std::chrono::steady_clock::time_point sampled_at_{};
  uint64_t cpu_ticks_ = 0;
  bool cpu_baseline_ = false;
  ProcessResources usage_;
};
}  // namespace keyframe
#endif
