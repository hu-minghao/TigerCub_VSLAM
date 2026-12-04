#ifndef VSLAM_KEYFRAME_LOCAL_BA_SCHEDULER_H_
#define VSLAM_KEYFRAME_LOCAL_BA_SCHEDULER_H_

#include <chrono>
#include <filesystem>
#include <fstream>
#include <functional>
#include <optional>
#include <string>
#include <thread>

#include "extras/vslam_keyframe_localization/bundle_worker.h"

namespace keyframe {
class LocalMappingBackend;

struct LocalBaScheduleStatistics {
  size_t requested = 0, submitted = 0, superseded = 0, skipped = 0;
  size_t cancelled = 0, deferred = 0;
  double drain_ms = 0;
};
struct LocalBaServiceResult {
  BundleSubmitMetrics feedback, submission;
  bool attempted = false;
};
struct LocalBaFinishResult {
  LocalBaServiceResult service;
  BundleSubmitMetrics finished;
};

// Owner-thread single-slot intent. It never retains a borrowed map or a window.
class LocalBaScheduler {
 public:
  LocalBaScheduler(const std::filesystem::path& output, bool profiling);
  ~LocalBaScheduler() noexcept;
  LocalBaScheduler(const LocalBaScheduler&) = delete;
  LocalBaScheduler& operator=(const LocalBaScheduler&) = delete;
  void Request(const LocalMappingBackend& backend);
  LocalBaServiceResult Service(LocalMappingBackend& backend,
                               BundleWorker& worker, int frame);
  LocalBaFinishResult Finish(
      LocalMappingBackend& backend, BundleWorker& worker,
      const std::function<void()>& cancel_checkpoint = {});
  void CancelPending(const std::string& reason);
  bool pending() const;
  LocalBaScheduleStatistics Statistics() const;
  void Flush();

 private:
  struct Intent {
    uint64_t serial = 0;
    int frame = -1;
    int64_t timestamp = 0;
    LocalMapToken source;
    std::chrono::steady_clock::time_point requested_at;
    bool deferred = false;
  };
  void CheckThread() const;
  void Record(const Intent& intent, int frame, const char* event,
              const char* reason, const LocalMapToken* submitted = nullptr);
  void End(int frame, const char* event, const char* reason, size_t& counter,
           const LocalMapToken* submitted = nullptr);
  void CancelNoThrow(int frame, const char* reason) noexcept;
  void Defer(int frame);

  const std::thread::id thread_;
  const std::filesystem::path output_;
  const bool profiling_;
  bool closed_ = false, log_failed_ = false;
  uint64_t serial_ = 0;
  SessionId session_ = 0;
  int last_frame_ = -1;
  int64_t last_timestamp_ = 0;
  std::optional<Intent> pending_;
  LocalBaScheduleStatistics statistics_;
  std::ofstream log_;
};
}  // namespace keyframe
#endif
