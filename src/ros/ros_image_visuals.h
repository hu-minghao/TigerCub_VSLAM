#ifndef TIGER_VSLAM_ROS_IMAGE_VISUALS_H_
#define TIGER_VSLAM_ROS_IMAGE_VISUALS_H_

#include <ros/ros.h>

#include <chrono>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <optional>
#include <thread>

#include "tiger_vslam/feature_history.h"

namespace keyframe {

// A bounded queue carries feature history to the rendering thread. It only
// draws the latest available frame, and retains one pending loop event.
class RosImageVisuals {
 public:
  RosImageVisuals(ros::NodeHandle& node, const StereoSequence& sequence,
                  double image_rate);
  ~RosImageVisuals();

  void OnFrame(const StereoImages& images, const StereoFrame& frame,
               const FrameDiagnostics& diagnostics);
  void OnLoop(const LoopEvent& event);

 private:
  struct FrameJob {
    StereoImages images;
    StereoFrame frame;
    std::vector<Observation> candidates;
  };
  void Render();
  void PublishFrame(const FrameJob& job, const std::vector<RuntimeFeature>& features);
  void PublishLoop(const LoopEvent& event);

  const StereoSequence& sequence_;
  ros::Publisher feature_tracking_, stereo_matches_, loop_matches_;
  FeatureHistory history_;
  const std::chrono::duration<double> interval_;
  std::mutex mutex_;
  std::condition_variable ready_;
  std::deque<FrameJob> pending_frames_;
  std::optional<LoopEvent> pending_loop_;
  bool stopping_ = false;
  std::thread worker_;
};

}  // namespace keyframe

#endif
