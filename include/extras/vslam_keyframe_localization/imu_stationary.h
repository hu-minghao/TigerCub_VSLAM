#ifndef VSLAM_EXTRAS_IMU_STATIONARY_H_
#define VSLAM_EXTRAS_IMU_STATIONARY_H_
#include "extras/vslam_keyframe_localization/imu.h"
namespace keyframe {
struct StationaryWindow {
  int64_t begin = 0, end = 0;
  int features = 0, cells = 0;
  double median = 0, p95 = 0;
  Vector3 gyro_mean = Vector3::Zero();
  Vector3 gyro_std = Vector3::Zero(), acceleration_std = Vector3::Zero();
};
// Uses image coordinates and sensor samples only, never poses or ground truth.
std::vector<StationaryWindow> DetectStationary(
    const std::vector<StereoFrame>& frames, const ImuData& imu, cv::Size size);
bool StationaryEvidence(const std::vector<StereoFrame>& frames,
                        const std::vector<ImuSample>& samples, cv::Size size,
                        StationaryWindow& result);
void WriteStationary(const std::filesystem::path& path,
                     const std::vector<StationaryWindow>& windows);
}  // namespace keyframe
#endif
