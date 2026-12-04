#include "extras/vslam_keyframe_localization/local_ba_scheduler.h"

#include <iomanip>
#include <locale>
#include <stdexcept>
#include <utility>

#include "extras/vslam_keyframe_localization/local_mapping_backend.h"

namespace keyframe {
namespace {
double Elapsed(std::chrono::steady_clock::time_point start) {
  return std::chrono::duration<double, std::milli>(
             std::chrono::steady_clock::now() - start)
      .count();
}
bool SameContext(const LocalMapToken& a, const LocalMapToken& b) {
  return a.session && a.session == b.session &&
         a.calibration_version == b.calibration_version &&
         a.noise_version == b.noise_version;
}
}  // namespace
LocalBaScheduler::LocalBaScheduler(const std::filesystem::path& output,
                                   bool profiling)
    : thread_(std::this_thread::get_id()),
      output_(output),
      profiling_(profiling) {}
LocalBaScheduler::~LocalBaScheduler() noexcept {
  CancelNoThrow(-1, "scheduler destruction");
}
void LocalBaScheduler::CheckThread() const {
  if (std::this_thread::get_id() != thread_)
    throw std::logic_error("Local BA scheduler accessed off owner thread");
}
bool LocalBaScheduler::pending() const {
  CheckThread();
  return pending_.has_value();
}
LocalBaScheduleStatistics LocalBaScheduler::Statistics() const {
  CheckThread();
  return statistics_;
}
void LocalBaScheduler::Record(const Intent& intent, int frame,
                              const char* event, const char* reason,
                              const LocalMapToken* submitted) {
  if (!profiling_) return;
  if (log_failed_) throw std::runtime_error("Local BA schedule log failed");
  try {
    if (!log_.is_open()) {
      std::filesystem::create_directories(output_);
      log_.imbue(std::locale::classic());
      log_.open(output_ / "local_ba_schedule.csv");
      log_ << "request,trigger_frame,trigger_timestamp,service_frame,event,"
              "reason,wait_ms,request_revision,request_geometry_generation,"
              "submit_revision,submit_geometry_generation\n";
    }
    log_ << intent.serial << ',' << intent.frame << ',' << intent.timestamp
         << ',' << frame << ',' << event << ',' << reason << ','
         << std::setprecision(17) << Elapsed(intent.requested_at) << ','
         << intent.source.revision << ',' << intent.source.geometry_generation
         << ',';
    if (submitted) log_ << submitted->revision;
    log_ << ',';
    if (submitted) log_ << submitted->geometry_generation;
    log_ << '\n';
    if (!log_) throw std::runtime_error("Cannot write local BA schedule log");
  } catch (...) {
    log_failed_ = true;
    throw;
  }
}
void LocalBaScheduler::End(int frame, const char* event, const char* reason,
                           size_t& counter, const LocalMapToken* submitted) {
  if (!pending_) return;
  // Retire before I/O so a logging error cannot create a second terminal event.
  auto intent = std::move(*pending_);
  pending_.reset();
  ++counter;
  Record(intent, frame, event, reason, submitted);
}
void LocalBaScheduler::CancelNoThrow(int frame, const char* reason) noexcept {
  try {
    End(frame, "cancelled", reason, statistics_.cancelled);
  } catch (...) {
    // Counters and intent retirement precede logging; preserve the exception.
  }
}
void LocalBaScheduler::CancelPending(const std::string&) {
  CheckThread();
  End(-1, "cancelled", "explicit cancellation", statistics_.cancelled);
}
void LocalBaScheduler::Request(const LocalMappingBackend& backend) {
  CheckThread();
  try {
    if (closed_) throw std::logic_error("Local BA scheduler is finished");
    const auto source = backend.CurrentToken();
    if (session_ && session_ != source.session)
      throw std::invalid_argument("Local BA request changed owner session");
    const auto map = backend.Read();
    if (map.keyframes.empty())
      throw std::invalid_argument("Local BA request has no committed keyframe");
    const int id = map.keyframes.back();
    if (id < 0 || static_cast<size_t>(id) >= map.frames.size() ||
        map.frames[id].id != id || !map.frames[id].keyframe)
      throw std::invalid_argument("Invalid committed local BA keyframe");
    const int64_t timestamp = map.frames[id].timestamp;
    if (id <= last_frame_) return;
    if (session_ && timestamp <= last_timestamp_)
      throw std::invalid_argument("Nonmonotonic local BA keyframe identity");
    Intent intent{
        ++serial_, id, timestamp, source, std::chrono::steady_clock::now(),
        false};
    End(-1, "superseded", "newer keyframe", statistics_.superseded);
    session_ = source.session;
    last_frame_ = id;
    last_timestamp_ = timestamp;
    pending_ = std::move(intent);
    ++statistics_.requested;
    Record(*pending_, -1, "requested", "committed keyframe");
  } catch (...) {
    CancelNoThrow(-1, "request exception");
    throw;
  }
}
void LocalBaScheduler::Defer(int frame) {
  if (pending_->deferred) return;
  pending_->deferred = true;
  ++statistics_.deferred;
  Record(*pending_, frame, "deferred", "worker busy");
}
LocalBaServiceResult LocalBaScheduler::Service(LocalMappingBackend& backend,
                                               BundleWorker& worker,
                                               int frame) {
  CheckThread();
  try {
    if (frame != backend.CurrentToken().reference_frame)
      throw std::invalid_argument("Local BA service requires current frame");
    LocalBaServiceResult result;
    // Result-ready occupies the worker slot until owner validation consumes it.
    result.feedback = backend.ApplyBundleFeedback(worker);
    if (!pending_) return result;
    const auto load = worker.Load();
    const auto source = backend.CurrentToken();
    const auto map = backend.Read();
    const auto& intent = *pending_;
    if (!SameContext(intent.source, source)) {
      End(frame, "cancelled", "foreign request context", statistics_.cancelled);
    } else if (intent.frame < 0 ||
               static_cast<size_t>(intent.frame) >= map.frames.size() ||
               map.frames[intent.frame].id != intent.frame ||
               map.frames[intent.frame].timestamp != intent.timestamp ||
               !map.frames[intent.frame].keyframe) {
      End(frame, "cancelled", "missing request keyframe",
          statistics_.cancelled);
    } else if (load.stopping) {
      End(frame, "cancelled", "worker stopping", statistics_.cancelled);
    } else if (!load.submission_available) {
      Defer(frame);
    } else {
      result.attempted = true;
      result.submission = worker.SubmitTagged(
          map.frames, map.points, map.keyframes,
          {source, source.reference_frame, source.reference_timestamp});
      if (result.submission.submitted)
        End(frame, "submitted", "current window", statistics_.submitted,
            &source);
      else if (result.submission.busy) {
        if (worker.Load().stopping)
          End(frame, "cancelled", "worker stopping", statistics_.cancelled);
        else
          Defer(frame);
      } else
        End(frame, "skipped_unusable", "unusable window", statistics_.skipped);
    }
    return result;
  } catch (...) {
    CancelNoThrow(frame, "service exception");
    throw;
  }
}
LocalBaFinishResult LocalBaScheduler::Finish(
    LocalMappingBackend& backend, BundleWorker& worker,
    const std::function<void()>& cancel_checkpoint) {
  CheckThread();
  closed_ = true;
  const auto start = std::chrono::steady_clock::now();
  try {
    // Keep submission open until the old result has been consumed and the last
    // current window has been built. Only the final feedback call stops worker.
    if (cancel_checkpoint) cancel_checkpoint();
    worker.WaitUntilIdle();
    if (cancel_checkpoint) cancel_checkpoint();
    LocalBaFinishResult result;
    result.service =
        Service(backend, worker, backend.CurrentToken().reference_frame);
    result.finished = backend.ApplyBundleFeedback(worker, true);
    statistics_.drain_ms += Elapsed(start);
    return result;
  } catch (...) {
    statistics_.drain_ms += Elapsed(start);
    CancelNoThrow(-1, "finish exception");
    throw;
  }
}
void LocalBaScheduler::Flush() {
  CheckThread();
  try {
    if (log_failed_) throw std::runtime_error("Local BA schedule log failed");
    if (!log_.is_open()) return;
    log_.flush();
    if (!log_) {
      log_failed_ = true;
      throw std::runtime_error("Cannot flush local BA schedule log");
    }
  } catch (...) {
    CancelNoThrow(-1, "log failure");
    throw;
  }
}
}  // namespace keyframe
