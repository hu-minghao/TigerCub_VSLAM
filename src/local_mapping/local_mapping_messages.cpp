#include "extras/vslam_keyframe_localization/local_mapping_messages.h"

#include <stdexcept>
#include <utility>

namespace keyframe {
LocalMappingMessageQueue::LocalMappingMessageQueue(size_t capacity)
    : capacity_(capacity) {
  if (capacity_ == 0)
    throw std::invalid_argument(
        "Local mapping queue capacity must be positive");
}
LocalMappingSubmit LocalMappingMessageQueue::TryPush(
    LocalMappingMessage message) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (closed_) return LocalMappingSubmit::kClosed;
    if (queue_.size() >= capacity_) return LocalMappingSubmit::kRetryRequired;
    queue_.push_back(std::move(message));
  }
  ready_.notify_one();
  return LocalMappingSubmit::kAccepted;
}
bool LocalMappingMessageQueue::TryPop(LocalMappingMessage& message) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (queue_.empty()) return false;
  message = std::move(queue_.front());
  queue_.pop_front();
  return true;
}
bool LocalMappingMessageQueue::WaitPop(LocalMappingMessage& message) {
  std::unique_lock<std::mutex> lock(mutex_);
  ready_.wait(lock, [&] { return closed_ || !queue_.empty(); });
  if (queue_.empty()) return false;
  message = std::move(queue_.front());
  queue_.pop_front();
  return true;
}
void LocalMappingMessageQueue::Close() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    closed_ = true;
  }
  ready_.notify_all();
}
bool LocalMappingMessageQueue::closed() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return closed_;
}
size_t LocalMappingMessageQueue::size() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return queue_.size();
}
}  // namespace keyframe
