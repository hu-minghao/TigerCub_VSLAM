#ifndef VSLAM_EXTRAS_STEREO_IMAGE_PREFETCH_H_
#define VSLAM_EXTRAS_STEREO_IMAGE_PREFETCH_H_

#include <condition_variable>
#include <cstddef>
#include <deque>
#include <exception>
#include <functional>
#include <mutex>
#include <thread>

#include "extras/vslam_keyframe_localization/euroc.h"

namespace keyframe {

struct PreparedStereoImages {
  int frame = -1;
  StereoImages images;
  double source_read_ms = 0;
  double acquire_wait_ms = 0;
  // Ready entries remaining after this frame is removed (excludes in-flight).
  size_t queue_depth = 0;
};

struct StereoImageInputStatistics {
  size_t capacity = 0;
  size_t read_count = 0;  // Completed loader attempts, including failures.
  size_t consumed_count = 0;
  size_t peak_cached = 0;  // Ready entries plus the in-flight read.
  double source_read_total_ms = 0, source_read_max_ms = 0;
  double acquire_wait_total_ms = 0, acquire_wait_max_ms = 0;
  double stop_join_ms = 0;
};

// One sequential producer and one consuming thread. Loader must return owned
// buffers and must not mutate published images. Call Stop before the loader's
// reader is destroyed or used for offline random access. An in-flight Read
// cannot be interrupted: Stop (and destruction) waits for that call to return.
class StereoImagePrefetcher {
 public:
  using Loader = std::function<StereoImages(int)>;
  static constexpr size_t kByteBudget = 32 * 1024 * 1024;
  static constexpr size_t kMaxCapacity = 16;

  static size_t CapacityForDimensions(int width, int height);
  StereoImagePrefetcher(int first_frame, int end_frame, size_t capacity,
                        Loader loader);
  ~StereoImagePrefetcher() noexcept;
  StereoImagePrefetcher(const StereoImagePrefetcher&) = delete;
  StereoImagePrefetcher& operator=(const StereoImagePrefetcher&) = delete;

  // Range is [first_frame, end_frame). Wrong IDs never consume an entry.
  // Checkpoints run on the consuming thread, outside the queue lock; throwing
  // cancels this acquisition without consuming an entry. The owner must Stop
  // during unwind (the destructor also does so). Errors surface at their frame.
  PreparedStereoImages Next(
      int expected_frame, const std::function<void()>& cancel_checkpoint = {});
  void Stop();
  StereoImageInputStatistics Statistics() const;

 private:
  struct Entry {
    PreparedStereoImages prepared;
    std::exception_ptr failure;
  };
  void Produce(int first_frame);

  const int end_frame_;
  int next_frame_;
  const size_t capacity_;
  Loader loader_;
  mutable std::mutex mutex_;
  std::mutex stop_mutex_;
  std::condition_variable ready_, space_;
  std::deque<Entry> queue_;
  StereoImageInputStatistics statistics_;
  bool stopped_ = false;
  std::thread worker_;
};

}  // namespace keyframe
#endif  // VSLAM_EXTRAS_STEREO_IMAGE_PREFETCH_H_
