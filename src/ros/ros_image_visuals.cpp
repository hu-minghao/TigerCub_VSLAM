#include "ros_image_visuals.h"

#include <cv_bridge/cv_bridge.h>

#include <algorithm>
#include <cmath>
#include <opencv2/imgproc.hpp>
#include <stdexcept>
#include <string>
#include <utility>

namespace keyframe {
namespace {
void Publish(const ros::Publisher& publisher, const cv::Mat& image,
             int64_t timestamp) {
  std_msgs::Header header;
  header.stamp.fromNSec(static_cast<uint64_t>(timestamp));
  header.frame_id = "camera_left_optical";
  publisher.publish(cv_bridge::CvImage(header, "bgr8", image).toImageMsg());
}

cv::Mat Bgr(const cv::Mat& gray) {
  cv::Mat output;
  cv::cvtColor(gray, output, cv::COLOR_GRAY2BGR);
  return output;
}

bool Inside(const cv::Point2f& point, cv::Size size) {
  return std::isfinite(point.x) && std::isfinite(point.y) && point.x >= 0 &&
         point.y >= 0 && point.x < size.width && point.y < size.height;
}

cv::Scalar TrackColor(double age) {
  constexpr double kAgeMaximum = 5;
  const double position = std::clamp(age / kAgeMaximum, 0.0, 1.0) * 3;
  const cv::Scalar palette[] = {
      {255, 139, 67}, {223, 230, 46}, {85, 222, 248}, {85, 102, 255}};
  const int index = std::min(2, static_cast<int>(position));
  const double alpha = position - index;
  return palette[index] * (1 - alpha) + palette[index + 1] * alpha;
}

void AddTitle(cv::Mat& image, const std::string& caption,
              const cv::Scalar& color = {246, 238, 229}) {
  constexpr int kHeader = 29;
  cv::copyMakeBorder(image, image, kHeader, 0, 0, 0, cv::BORDER_CONSTANT,
                     {30, 22, 15});
  cv::putText(image, caption, {9, 20}, cv::FONT_HERSHEY_SIMPLEX, .47, color, 1,
              cv::LINE_AA);
}

void DrawTail(cv::Mat& image, const RuntimeFeature& feature,
              const cv::Scalar& color) {
  double remaining = 20;
  const int end = static_cast<int>(feature.tail.size()) - 1;
  for (int i = end; i > std::max(0, end - 2) && remaining > 0.01; --i) {
    const auto from = feature.tail[i];
    const auto to = feature.tail[i - 1];
    if (!Inside(from, image.size()) || !Inside(to, image.size())) break;
    const double distance = cv::norm(from - to);
    if (distance < .01) continue;
    const double used = std::min(remaining, distance);
    const auto clipped = from + (to - from) * (used / distance);
    cv::line(image, from, clipped, color * (.7 * remaining / 20), 1,
             cv::LINE_AA);
    remaining -= used;
  }
}

cv::Mat TrackingOverlay(const cv::Mat& left,
                        const std::vector<RuntimeFeature>& features,
                        int frame) {
  auto output = Bgr(left);
  for (const auto& feature : features) {
    if (!Inside(feature.pixel, left.size())) continue;
    const auto color = TrackColor(feature.age_seconds);
    if (feature.state == FeatureState::kLost) {
      cv::circle(output, feature.pixel, 3, {193, 180, 169}, 1, cv::LINE_AA);
    } else if (feature.state == FeatureState::kRejected) {
      cv::drawMarker(output, feature.pixel, {107, 107, 255},
                     cv::MARKER_TILTED_CROSS, 7, 1, cv::LINE_AA);
    } else {
      DrawTail(output, feature, color);
      cv::circle(output, feature.pixel, 2, color, cv::FILLED, cv::LINE_AA);
      if (feature.state == FeatureState::kNew)
        cv::circle(output, feature.pixel, 4, {255, 255, 255}, 1, cv::LINE_AA);
    }
  }
  AddTitle(output, "Feature tracking | frame " + std::to_string(frame));
  return output;
}

cv::Mat StereoOverlay(const StereoImages& images,
                      const std::vector<RuntimeFeature>& features, int frame,
                      StereoImageMode mode) {
  cv::Mat output;
  cv::hconcat(Bgr(images.left), Bgr(images.right), output);
  const auto count =
      std::count_if(features.begin(), features.end(),
                    [](const RuntimeFeature& f) { return f.stereo; });
  const auto stride = std::max<decltype(count)>(1, (count + 119) / 120);
  int matched = 0;
  for (const auto& feature : features) {
    if (!feature.stereo || !Inside(feature.pixel, images.left.size()) ||
        !Inside(feature.right, images.right.size()))
      continue;
    const auto color = TrackColor(feature.age_seconds);
    const auto right = feature.right + cv::Point2f(images.left.cols, 0);
    if (matched++ % stride == 0)
      cv::line(output, feature.pixel, right, color * .65, 1, cv::LINE_AA);
    cv::circle(output, feature.pixel, 2, color, cv::FILLED, cv::LINE_AA);
    cv::circle(output, right, 2, color, cv::FILLED, cv::LINE_AA);
  }
  AddTitle(
      output,
      std::string(mode == StereoImageMode::kRawModel ? "Raw" : "Rectified") +
          " stereo | frame " + std::to_string(frame) + " | " +
          std::to_string(matched) + " matches");
  return output;
}

cv::Mat LoopOverlay(const cv::Mat& reference, const cv::Mat& current,
                    const LoopEvent& event) {
  cv::Mat output;
  cv::hconcat(Bgr(reference), Bgr(current), output);
  const cv::Scalar color =
      event.accepted ? cv::Scalar(208, 128, 240) : cv::Scalar(107, 107, 255);
  for (const auto& match : event.match_pixels) {
    const cv::Point2f left(match.reference_x, match.reference_y);
    const cv::Point2f right(match.current_x, match.current_y);
    if (!Inside(left, reference.size()) || !Inside(right, current.size()))
      continue;
    const auto shifted = right + cv::Point2f(reference.cols, 0);
    cv::line(output, left, shifted, color * .75, 1, cv::LINE_AA);
    cv::circle(output, left, 2, color, cv::FILLED, cv::LINE_AA);
    cv::circle(output, shifted, 2, color, cv::FILLED, cv::LINE_AA);
  }
  AddTitle(output,
           "Loop " + std::to_string(event.reference) + " -> " +
               std::to_string(event.current) + " | " + event.stage + " | " +
               std::to_string(event.inliers) + " inliers",
           color);
  return output;
}
}  // namespace

RosImageVisuals::RosImageVisuals(ros::NodeHandle& node,
                                 const StereoSequence& sequence,
                                 double image_rate)
    : sequence_(sequence),
      feature_tracking_(
          node.advertise<sensor_msgs::Image>("feature_tracking", 1, true)),
      stereo_matches_(
          node.advertise<sensor_msgs::Image>("stereo_matches", 1, true)),
      loop_matches_(
          node.advertise<sensor_msgs::Image>("loop_matches", 1, true)),
      interval_(1 / image_rate),
      worker_([this] { Render(); }) {}

RosImageVisuals::~RosImageVisuals() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stopping_ = true;
  }
  ready_.notify_one();
  worker_.join();
}

void RosImageVisuals::OnFrame(const StereoImages& images,
                              const StereoFrame& frame,
                              const FrameDiagnostics& diagnostics) {
  FrameJob job{images, frame, diagnostics.candidates};
  {
    std::lock_guard<std::mutex> lock(mutex_);
    constexpr size_t kPendingFrames = 4;
    if (pending_frames_.size() == kPendingFrames) pending_frames_.pop_front();
    pending_frames_.push_back(std::move(job));
  }
  ready_.notify_one();
}

void RosImageVisuals::OnLoop(const LoopEvent& event) {
  const auto count = static_cast<int>(sequence_.timestamps().size());
  if (event.match_pixels.empty() || event.reference < 0 || event.current < 0 ||
      event.reference >= count || event.current >= count)
    return;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (pending_loop_ && pending_loop_->accepted && !event.accepted) return;
    pending_loop_ = event;
  }
  ready_.notify_one();
}

void RosImageVisuals::Render() {
  bool published_loop = false;
  auto last_frame_publish = std::chrono::steady_clock::time_point{};
  for (;;) {
    std::deque<FrameJob> frames;
    std::optional<LoopEvent> loop;
    bool stopping;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      ready_.wait(lock, [&] {
        return stopping_ || !pending_frames_.empty() || pending_loop_;
      });
      stopping = stopping_;
      if (stopping && pending_frames_.empty() && !pending_loop_) return;
      frames.swap(pending_frames_);
      loop.swap(pending_loop_);
    }
    try {
      std::vector<RuntimeFeature> features;
      for (auto& frame : frames) {
        FrameDiagnostics diagnostics;
        diagnostics.candidates = std::move(frame.candidates);
        features = history_.Update(frame.frame, diagnostics);
      }
      const auto now = std::chrono::steady_clock::now();
      if (!frames.empty() &&
          (stopping || now - last_frame_publish >= interval_)) {
        PublishFrame(frames.back(), features);
        last_frame_publish = now;
      }
    } catch (const std::exception& error) {
      ROS_WARN_STREAM_THROTTLE(
          5, "Could not render frame diagnostics: " << error.what());
    }
    try {
      if (loop) {
        PublishLoop(*loop);
        published_loop = true;
      } else if (!frames.empty() && !published_loop) {
        cv::Mat waiting(32, 720, CV_8UC3, cv::Scalar(30, 22, 15));
        AddTitle(waiting, "Waiting for geometric loop matches");
        Publish(loop_matches_, waiting, frames.back().frame.timestamp);
        published_loop = true;
      }
    } catch (const std::exception& error) {
      ROS_WARN_STREAM_THROTTLE(
          5, "Could not render loop diagnostics: " << error.what());
    }
  }
}

void RosImageVisuals::PublishFrame(
    const FrameJob& job, const std::vector<RuntimeFeature>& features) {
  Publish(feature_tracking_,
          TrackingOverlay(job.images.left, features, job.frame.id),
          job.frame.timestamp);
  Publish(
      stereo_matches_,
      StereoOverlay(job.images, features, job.frame.id, sequence_.imageMode()),
      job.frame.timestamp);
}

void RosImageVisuals::PublishLoop(const LoopEvent& event) {
  const auto reference = sequence_.Read(event.reference);
  const auto current = sequence_.Read(event.current);
  Publish(loop_matches_, LoopOverlay(reference.left, current.left, event),
          sequence_.timestamps().at(event.current));
}
}  // namespace keyframe
