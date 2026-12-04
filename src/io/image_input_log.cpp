#include "extras/vslam_keyframe_localization/image_input_log.h"

#include <iomanip>
#include <locale>
#include <stdexcept>

namespace keyframe {
ImageInputLog::ImageInputLog(const std::filesystem::path& output, bool profile,
                             StereoImageMode image_mode, int first_frame,
                             int end_frame, StereoImagePrefetcher& input)
    : output_(output),
      image_mode_(image_mode),
      first_frame_(first_frame),
      end_frame_(end_frame),
      input_(input) {
  if (!profile) return;
  csv_.open(output / "image_input.csv");
  if (!csv_) throw std::runtime_error("Cannot write image input CSV");
  csv_.imbue(std::locale::classic());
  csv_ << "frame,source_read_ms,acquire_wait_ms,queue_depth\n"
       << std::setprecision(12);
  csv_.flush();
  if (!csv_) throw std::runtime_error("Cannot write image input CSV header");
}

ImageInputLog::~ImageInputLog() noexcept {
  if (finished_) return;
  try {
    Finish();
  } catch (...) {
    // Preserve the exception which caused processing to unwind. Normal
    // completion calls Finish explicitly and propagates any logging error.
  }
}

void ImageInputLog::Record(const PreparedStereoImages& prepared) {
  if (!csv_.is_open()) return;
  csv_ << prepared.frame << ',' << prepared.source_read_ms << ','
       << prepared.acquire_wait_ms << ',' << prepared.queue_depth << '\n';
  csv_.flush();
  if (!csv_) throw std::runtime_error("Cannot write image input CSV row");
}

void ImageInputLog::Finish() {
  if (finished_) return;
  input_.Stop();
  const auto s = input_.Statistics();
  std::ofstream json(output_ / "image_input.json");
  if (!json) throw std::runtime_error("Cannot write image input summary");
  json.imbue(std::locale::classic());
  json << std::setprecision(12)
       << "{\n  \"schema_version\":1,\n  \"mode\":\"bounded_prefetch\",\n"
       << "  \"image_mode\":\""
       << (image_mode_ == StereoImageMode::kRawModel ? "raw" : "rectified")
       << "\",\n  \"first_frame\":" << first_frame_
       << ",\n  \"end_frame_exclusive\":" << end_frame_
       << ",\n  \"capacity\":" << s.capacity
       << ",\n  \"byte_budget\":" << StereoImagePrefetcher::kByteBudget
       << ",\n  \"read_count\":" << s.read_count
       << ",\n  \"read_count_semantics\":"
          "\"completed_loader_attempts_including_failures\",\n"
       << "  \"consumed_count\":" << s.consumed_count
       << ",\n  \"peak_cached\":" << s.peak_cached
       << ",\n  \"peak_cached_semantics\":\"ready_plus_inflight_pairs\",\n"
       << "  \"source_read_total_ms\":" << s.source_read_total_ms
       << ",\n  \"source_read_max_ms\":" << s.source_read_max_ms
       << ",\n  "
          "\"source_read_semantics\":\"original_reader_call_including_"
          "failures\",\n"
       << "  \"acquire_wait_total_ms\":" << s.acquire_wait_total_ms
       << ",\n  \"acquire_wait_max_ms\":" << s.acquire_wait_max_ms
       << ",\n  \"acquire_wait_semantics\":\"successful_next_call_elapsed\",\n"
       << "  \"stop_join_ms\":" << s.stop_join_ms
       << ",\n  \"stopped\":true,\n  \"range_completed\":"
       << (s.consumed_count == static_cast<size_t>(end_frame_ - first_frame_)
               ? "true"
               : "false")
       << "\n}\n";
  json.flush();
  if (!json) throw std::runtime_error("Cannot finish image input summary");
  finished_ = true;
}
}  // namespace keyframe
