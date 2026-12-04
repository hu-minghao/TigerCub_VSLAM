#ifndef VSLAM_KEYFRAME_RUNTIME_CANCELLATION_H_
#define VSLAM_KEYFRAME_RUNTIME_CANCELLATION_H_

namespace keyframe {
// Typed cancellation shared by the runtime controller and the local mapping
// worker. It is intentionally not a std::exception: cancellation is a control
// flow signal, not an error, and must survive a worker transaction boundary.
struct Cancelled {};
}  // namespace keyframe
#endif  // VSLAM_KEYFRAME_RUNTIME_CANCELLATION_H_
