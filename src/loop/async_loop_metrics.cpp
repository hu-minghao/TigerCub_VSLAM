#include "extras/vslam_keyframe_localization/async_loop_metrics.h"

#include <iomanip>
#include <stdexcept>

namespace keyframe {

AsyncLoopMetrics::AsyncLoopMetrics(const std::filesystem::path& output,
                                   bool profile_frontend, bool async_enabled)
    : output_(output), async_enabled_(async_enabled) {
  std::filesystem::create_directories(output);
  if (profile_frontend) {
    frontend_profile_.open(output / "frontend_profile.csv");
    if (!frontend_profile_)
      throw std::runtime_error("Cannot write frontend profile");
    frontend_profile_
        << "frame,frontend_total_ms,enqueue_ms,apply_total_ms,apply_prepare_ms,"
           "apply_publish_ms,queue_size,processed,accepted_proposals,"
           "applied_corrections,epoch\n"
        << std::setprecision(12);
  }
}

void AsyncLoopMetrics::RecordFrontendFrame(
    int frame_id, double total_ms, double enqueue_ms, double apply_ms,
    double prepare_ms, double publish_ms, const AsyncLoopStatistics& statistics,
    int applied, uint64_t epoch) {
  if (!frontend_profile_.is_open()) return;
  frontend_profile_ << frame_id << ',' << total_ms << ',' << enqueue_ms << ','
                    << apply_ms << ',' << prepare_ms << ',' << publish_ms << ','
                    << statistics.queue_size << ',' << statistics.processed
                    << ',' << statistics.accepted_proposals << ',' << applied
                    << ',' << epoch << '\n';
  frontend_profile_.flush();
  if (!frontend_profile_)
    throw std::runtime_error("Cannot write frontend profile row");
}

void AsyncLoopMetrics::WriteSummary(const AsyncLoopStatistics& statistics,
                                    int applied, double drain_ms,
                                    double frontend_elapsed_ms,
                                    double system_elapsed_ms,
                                    const std::string& vocabulary_sha256) {
  if (!async_enabled_) return;
  std::ofstream output(output_ / "async_summary.json");
  if (!output) throw std::runtime_error("Cannot write async loop summary");
  output << std::setprecision(12) << "{\"input_tasks\":" << statistics.enqueued
         << ",\"processed_tasks\":" << statistics.processed
         << ",\"cancelled_tasks\":" << statistics.cancelled
         << ",\"failed_tasks\":" << statistics.failed_tasks
         << ",\"accepted_proposals\":" << statistics.accepted_proposals
         << ",\"applied_corrections\":" << applied
         << ",\"peak_queue_size\":" << statistics.peak_queue_size
         << ",\"peak_cached_images\":" << statistics.peak_cached_images
         << ",\"drain_ms\":" << drain_ms
         << ",\"frontend_elapsed_ms\":" << frontend_elapsed_ms
         << ",\"system_elapsed_ms\":" << system_elapsed_ms
         << ",\"loop_vocabulary_sha256\":\"" << vocabulary_sha256 << "\"}\n";
  output.flush();
  if (!output) throw std::runtime_error("Cannot finish async loop summary");
}

}  // namespace keyframe
