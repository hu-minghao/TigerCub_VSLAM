#ifndef VSLAM_EXTRAS_ASYNC_LOOP_METRICS_H_
#define VSLAM_EXTRAS_ASYNC_LOOP_METRICS_H_

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <string>

#include "extras/vslam_keyframe_localization/async_loop_types.h"

namespace keyframe {

class AsyncLoopMetrics {
 public:
  AsyncLoopMetrics(const std::filesystem::path& output, bool profile_frontend,
                   bool async_enabled);

  void RecordFrontendFrame(int frame_id, double total_ms, double enqueue_ms,
                           double apply_ms, double prepare_ms,
                           double publish_ms,
                           const AsyncLoopStatistics& statistics, int applied,
                           uint64_t epoch);
  void WriteSummary(const AsyncLoopStatistics& statistics, int applied,
                    double drain_ms, double frontend_elapsed_ms,
                    double system_elapsed_ms,
                    const std::string& vocabulary_sha256);

 private:
  std::filesystem::path output_;
  std::ofstream frontend_profile_;
  bool async_enabled_ = false;
};

}  // namespace keyframe

#endif  // VSLAM_EXTRAS_ASYNC_LOOP_METRICS_H_
