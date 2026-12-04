#ifndef VSLAM_KEYFRAME_EVENT_STREAM_H_
#define VSLAM_KEYFRAME_EVENT_STREAM_H_
#include <filesystem>
#include <fstream>
#include <functional>

#include "extras/vslam_keyframe_localization/local_mapping_backend.h"
namespace keyframe {
// Drains owner records before calling external consumers. Scope exit guarantees
// a persisted cancellation; a throwing consumer is never invoked recursively.
class KeyframeEventStream {
 public:
  KeyframeEventStream(LocalMappingBackend& backend,
                      const std::filesystem::path& output,
                      std::function<void(const KeyframeEvent&)> consumer);
  ~KeyframeEventStream() noexcept;
  void Flush();
  void CancelPending(const std::string& reason);

 private:
  LocalMappingBackend& backend_;
  std::ofstream csv_, feedback_csv_;
  std::function<void(const KeyframeEvent&)> consumer_;
};
}  // namespace keyframe
#endif
