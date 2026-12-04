#include "rosbag_stereo_input.h"

#include <cv_bridge/cv_bridge.h>
#include <ros/console.h>
#include <rosbag/bag.h>
#include <rosbag/view.h>
#include <sensor_msgs/image_encodings.h>

#include <mutex>
#include <stdexcept>
#include <utility>

namespace keyframe {
namespace {
struct BagImage {
  int64_t timestamp;
  rosbag::MessageInstance message;
};

using BagStereoPair =
    std::pair<rosbag::MessageInstance, rosbag::MessageInstance>;

std::string Topic(const std::string& name) {
  if (name.empty()) throw std::invalid_argument("Stereo image topic is empty");
  return name.front() == '/' ? name : "/" + name;
}

cv::Mat Decode(const sensor_msgs::ImageConstPtr& image) {
  namespace encoding = sensor_msgs::image_encodings;
  const auto target =
      image->encoding == encoding::MONO16 ? encoding::MONO16 : encoding::MONO8;
  return cv_bridge::toCvCopy(image, target)->image;
}

class BagImages {
 public:
  BagImages(const std::filesystem::path& path, const std::string& left,
            const std::string& right, int64_t tolerance)
      : bag_(path.string(), rosbag::bagmode::Read) {
    const auto left_topic = Topic(left), right_topic = Topic(right);
    if (left_topic == right_topic || tolerance < 0)
      throw std::invalid_argument(
          "Stereo topics must differ and tolerance must be nonnegative");
    rosbag::View view(bag_, rosbag::TopicQuery({left_topic, right_topic}));
    std::vector<BagImage> left_images, right_images;
    for (const auto& message : view) {
      const auto image = message.instantiate<sensor_msgs::Image>();
      if (!image || image->header.stamp.isZero())
        throw std::runtime_error(
            "Stereo bag topics require stamped sensor_msgs/Image");
      const auto timestamp = static_cast<int64_t>(image->header.stamp.toNSec());
      auto& stream =
          Topic(message.getTopic()) == left_topic ? left_images : right_images;
      if (!stream.empty() && timestamp <= stream.back().timestamp)
        throw std::runtime_error(
            "Stereo bag image stamps must be strictly increasing per topic");
      stream.push_back({timestamp, message});
    }
    size_t l = 0, r = 0;
    while (l < left_images.size() && r < right_images.size()) {
      const auto difference =
          left_images[l].timestamp - right_images[r].timestamp;
      if (difference < -tolerance) {
        ++l;
      } else if (difference > tolerance) {
        ++r;
      } else {
        timestamps.push_back(left_images[l].timestamp);
        pairs_.emplace_back(left_images[l++].message,
                            right_images[r++].message);
      }
    }
    if (pairs_.empty())
      throw std::runtime_error("No synchronized stereo pairs found in bag");
    const auto unpaired =
        left_images.size() + right_images.size() - 2 * pairs_.size();
    ROS_INFO_STREAM("TigerVSLAM stereo bag pairs="
                    << pairs_.size() << " unpaired_images=" << unpaired);
  }

  StereoImages Read(int frame) {
    const auto& pair = pairs_.at(frame);
    sensor_msgs::ImageConstPtr left, right;
    {
      // The rosbag reader seeks within a shared file for each instantiation.
      std::lock_guard<std::mutex> lock(mutex_);
      left = pair.first.instantiate<sensor_msgs::Image>();
      right = pair.second.instantiate<sensor_msgs::Image>();
    }
    return {Decode(left), Decode(right)};
  }

  std::vector<int64_t> timestamps;

 private:
  rosbag::Bag bag_;
  std::vector<BagStereoPair> pairs_;
  std::mutex mutex_;
};
}  // namespace

StereoSequence OpenStereoBag(const std::filesystem::path& bag,
                             const std::string& left_topic,
                             const std::string& right_topic,
                             int64_t sync_tolerance_ns,
                             const StereoRigCalibration& calibration) {
  auto images = std::make_shared<BagImages>(bag, left_topic, right_topic,
                                            sync_tolerance_ns);
  auto timestamps = std::move(images->timestamps);
  return StereoSequence(
      calibration, std::move(timestamps),
      [images = std::move(images)](int frame) { return images->Read(frame); });
}
}  // namespace keyframe
