#include "extras/vslam_keyframe_localization/feature_parallel.h"

#include <algorithm>

namespace keyframe {

FeatureParallelExecutor::FeatureParallelExecutor(int threads)
    : threads_(std::max(1, std::min(8, threads))) {
  workers_.reserve(static_cast<size_t>(threads_));
  for (int i = 0; i < threads_; ++i)
    workers_.emplace_back(&FeatureParallelExecutor::Worker, this,
                          static_cast<size_t>(i));
}

FeatureParallelExecutor::~FeatureParallelExecutor() noexcept {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stopping_ = true;
  }
  wake_.notify_all();
  for (auto& worker : workers_)
    if (worker.joinable()) worker.join();
}

void FeatureParallelExecutor::Run(size_t count, const Task& task) {
  if (count == 0) return;
  if (threads_ == 1 || count == 1) {
    task(0, count);
    return;
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    task_ = task;
    count_ = count;
    active_ = static_cast<size_t>(threads_);
    failure_ = nullptr;
    ++generation_;
  }
  wake_.notify_all();
  std::exception_ptr failure;
  {
    std::unique_lock<std::mutex> lock(mutex_);
    finished_.wait(lock, [this] { return active_ == 0; });
    failure = failure_;
    failure_ = nullptr;
    task_ = nullptr;
  }
  if (failure) std::rethrow_exception(failure);
}

void FeatureParallelExecutor::Worker(size_t index) {
  size_t seen = 0;
  while (true) {
    Task task;
    size_t count = 0;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      wake_.wait(lock,
                 [this, seen] { return stopping_ || generation_ != seen; });
      if (stopping_) return;
      seen = generation_;
      task = task_;
      count = count_;
    }
    const size_t begin = count * index / static_cast<size_t>(threads_);
    const size_t end = count * (index + 1) / static_cast<size_t>(threads_);
    try {
      if (begin < end) task(begin, end);
    } catch (...) {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!failure_) failure_ = std::current_exception();
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (--active_ == 0) finished_.notify_one();
    }
  }
}

}  // namespace keyframe
