#ifndef VSLAM_EXTRAS_ASYNC_LOOP_WORKER_H_
#define VSLAM_EXTRAS_ASYNC_LOOP_WORKER_H_

#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <deque>
#include <exception>
#include <functional>
#include <mutex>
#include <optional>
#include <thread>
#include <vector>

#include "extras/vslam_keyframe_localization/async_loop_types.h"

namespace keyframe {

class AsyncLoopWorker {
 public:
  using Checkpoint = std::function<void()>;
  using PublishProposal = std::function<AsyncLoopAck(AsyncLoopProposal)>;
  using Processor = std::function<void(
      const AsyncLoopTask&, const PublishProposal&, const Checkpoint&)>;

  explicit AsyncLoopWorker(Processor processor,
                           size_t queued_image_cache_limit = 8);
  ~AsyncLoopWorker() noexcept;

  AsyncLoopWorker(const AsyncLoopWorker&) = delete;
  AsyncLoopWorker& operator=(const AsyncLoopWorker&) = delete;

  void Enqueue(const AsyncLoopTask& task);
  std::optional<AsyncLoopProposal> TryTakeProposal();
  void Acknowledge(AsyncLoopAck ack);
  std::vector<LoopEvent> TakeEvents();
  void RecordEvent(const LoopEvent& event);
  void CloseInput();
  bool IsFinished() const;
  bool WaitForActivity(std::chrono::milliseconds timeout);
  void Cancel();
  void Join();
  void ThrowIfFailed() const;
  AsyncLoopStatistics Statistics() const;

 private:
  struct QueuedTask {
    AsyncLoopTask task;
    bool cached_images = false;
    std::chrono::steady_clock::time_point enqueued_at;
  };

  void Run() noexcept;
  AsyncLoopAck Publish(AsyncLoopProposal proposal);
  void CheckCancelled() const;

  const Processor processor_;
  const size_t image_cache_limit_;
  mutable std::mutex mutex_;
  std::condition_variable activity_;
  std::condition_variable acknowledgement_ready_;
  std::deque<QueuedTask> queue_;
  std::optional<AsyncLoopProposal> proposal_;
  std::optional<AsyncLoopAck> acknowledgement_;
  uint64_t pending_sequence_ = 0;
  uint64_t pending_base_epoch_ = 0;
  bool pending_acknowledgement_ = false;
  std::vector<LoopEvent> events_;
  AsyncLoopStatistics statistics_;
  uint64_t next_sequence_ = 1;
  uint64_t activity_generation_ = 0;
  bool input_closed_ = false;
  bool cancel_requested_ = false;
  bool finished_ = false;
  std::exception_ptr failure_;
  std::thread thread_;
};

}  // namespace keyframe

#endif  // VSLAM_EXTRAS_ASYNC_LOOP_WORKER_H_
