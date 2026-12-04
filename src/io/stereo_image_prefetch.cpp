#include "extras/vslam_keyframe_localization/stereo_image_prefetch.h"

#include <algorithm>
#include <chrono>
#include <stdexcept>
#include <string>
#include <utility>

namespace keyframe {
namespace {
using Clock = std::chrono::steady_clock;
double Milliseconds(Clock::time_point start) {
  return std::chrono::duration<double, std::milli>(Clock::now() - start)
      .count();
}
std::exception_ptr ReadFailure(int frame) {
  // Preserve the source type and details, while identifying the failing frame.
  try {
    std::throw_with_nested(std::runtime_error(
        "Stereo image read failed at frame " + std::to_string(frame)));
  } catch (...) {
    return std::current_exception();
  }
}
}  // namespace

size_t StereoImagePrefetcher::CapacityForDimensions(int width, int height) {
  if (width <= 0 || height <= 0)
    throw std::invalid_argument("Stereo dimensions must be positive");
  // Divide before multiplying: even oversized input cannot overflow size_t.
  const size_t pairs = kByteBudget / 2 / static_cast<size_t>(width) /
                       static_cast<size_t>(height);
  return std::max(size_t{1}, std::min(kMaxCapacity, pairs));
}

StereoImagePrefetcher::StereoImagePrefetcher(int first_frame, int end_frame,
                                             size_t capacity, Loader loader)
    : end_frame_(end_frame),
      next_frame_(first_frame),
      capacity_(capacity),
      loader_(std::move(loader)) {
  if (first_frame < 0 || end_frame < first_frame || capacity == 0 || !loader_)
    throw std::invalid_argument(
        "Invalid stereo prefetch range/capacity/loader");
  statistics_.capacity = capacity_;
  if (first_frame != end_frame)
    worker_ = std::thread(&StereoImagePrefetcher::Produce, this, first_frame);
}

StereoImagePrefetcher::~StereoImagePrefetcher() noexcept { Stop(); }

void StereoImagePrefetcher::Produce(int first_frame) {
  for (int frame = first_frame; frame < end_frame_; ++frame) {
    Entry entry;
    entry.prepared.frame = frame;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      space_.wait(lock,
                  [this] { return stopped_ || queue_.size() < capacity_; });
      if (stopped_) return;
      // Reserve the in-flight slot before invoking a potentially blocking Read.
      statistics_.peak_cached =
          std::max(statistics_.peak_cached, queue_.size() + 1);
    }
    const auto start = Clock::now();
    try {
      entry.prepared.images = loader_(frame);
    } catch (...) {
      entry.failure = ReadFailure(frame);
    }
    entry.prepared.source_read_ms = Milliseconds(start);
    const bool failed = static_cast<bool>(entry.failure);
    {
      std::lock_guard<std::mutex> lock(mutex_);
      ++statistics_.read_count;
      statistics_.source_read_total_ms += entry.prepared.source_read_ms;
      statistics_.source_read_max_ms = std::max(statistics_.source_read_max_ms,
                                                entry.prepared.source_read_ms);
      if (stopped_) return;
      queue_.push_back(std::move(entry));
    }
    ready_.notify_one();
    if (failed) return;
  }
}

PreparedStereoImages StereoImagePrefetcher::Next(
    int expected_frame, const std::function<void()>& cancel_checkpoint) {
  const auto start = Clock::now();
  std::unique_lock<std::mutex> lock(mutex_);
  if (expected_frame != next_frame_)
    throw std::invalid_argument("Stereo images must be consumed in order");
  if (expected_frame >= end_frame_)
    throw std::out_of_range("Stereo image input range exhausted");
  while (true) {
    if (stopped_) throw std::runtime_error("Stereo image input stopped");
    // Hook code may inspect Statistics or throw a cancellation exception.
    // Never execute UI/hooks on the producer or under the queue mutex.
    if (cancel_checkpoint) {
      lock.unlock();
      cancel_checkpoint();
      lock.lock();
      if (stopped_) throw std::runtime_error("Stereo image input stopped");
    }
    if (!queue_.empty()) break;
    if (cancel_checkpoint) {
      ready_.wait_for(lock, std::chrono::milliseconds(10),
                      [this] { return stopped_ || !queue_.empty(); });
    } else {
      ready_.wait(lock, [this] { return stopped_ || !queue_.empty(); });
    }
  }
  if (queue_.front().failure) std::rethrow_exception(queue_.front().failure);
  auto result = std::move(queue_.front().prepared);
  queue_.pop_front();
  ++next_frame_;
  ++statistics_.consumed_count;
  result.queue_depth = queue_.size();
  result.acquire_wait_ms = Milliseconds(start);
  statistics_.acquire_wait_total_ms += result.acquire_wait_ms;
  statistics_.acquire_wait_max_ms =
      std::max(statistics_.acquire_wait_max_ms, result.acquire_wait_ms);
  lock.unlock();
  space_.notify_one();
  return result;
}

void StereoImagePrefetcher::Stop() {
  // Serialize concurrent/repeated callers without holding the producer lock
  // during join. A blocked Read must be allowed to publish its final timing.
  std::lock_guard<std::mutex> stop_lock(stop_mutex_);
  const auto start = Clock::now();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (stopped_) return;
    stopped_ = true;
    queue_.clear();
  }
  ready_.notify_all();
  space_.notify_all();
  if (worker_.joinable()) worker_.join();
  std::lock_guard<std::mutex> lock(mutex_);
  statistics_.stop_join_ms = Milliseconds(start);
}

StereoImageInputStatistics StereoImagePrefetcher::Statistics() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return statistics_;
}
}  // namespace keyframe
