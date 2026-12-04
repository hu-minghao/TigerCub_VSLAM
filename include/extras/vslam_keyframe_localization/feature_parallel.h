#ifndef VSLAM_EXTRAS_FEATURE_PARALLEL_H_
#define VSLAM_EXTRAS_FEATURE_PARALLEL_H_

#include <condition_variable>
#include <cstddef>
#include <exception>
#include <functional>
#include <mutex>
#include <thread>
#include <vector>

namespace keyframe {

class FeatureParallelExecutor {
 public:
  using Task = std::function<void(size_t begin, size_t end)>;

  explicit FeatureParallelExecutor(int threads);
  ~FeatureParallelExecutor() noexcept;

  FeatureParallelExecutor(const FeatureParallelExecutor&) = delete;
  FeatureParallelExecutor& operator=(const FeatureParallelExecutor&) = delete;

  int threads() const noexcept { return threads_; }
  void Run(size_t count, const Task& task);

 private:
  void Worker(size_t index);

  int threads_ = 1;
  std::vector<std::thread> workers_;
  std::mutex mutex_;
  std::condition_variable wake_;
  std::condition_variable finished_;
  Task task_;
  std::exception_ptr failure_;
  size_t count_ = 0;
  size_t active_ = 0;
  size_t generation_ = 0;
  bool stopping_ = false;
};

}  // namespace keyframe

#endif  // VSLAM_EXTRAS_FEATURE_PARALLEL_H_
