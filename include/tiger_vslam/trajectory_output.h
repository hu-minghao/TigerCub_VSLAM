#ifndef TIGER_VSLAM_TRAJECTORY_OUTPUT_H_
#define TIGER_VSLAM_TRAJECTORY_OUTPUT_H_

#include <cstdint>
#include <filesystem>
#include <iosfwd>
#include <string>
#include <vector>

#include "tiger_vslam/euroc.h"

namespace keyframe {

struct TrajectoryPoseRow {
  int64_t timestamp = 0;
  CameraPose pose;
  bool keyframe = false;
  std::string status;
  size_t observations = 0;
  bool valid = true;
};

TrajectoryPoseRow CaptureTrajectoryPoseRow(const StereoFrame& frame);
std::vector<TrajectoryPoseRow> CaptureTrajectoryPoseRows(
    const std::vector<StereoFrame>& frames);

void WriteTrajectoryRow(std::ostream& csv, std::ostream& tum,
                        const StereoFrame& frame, const Matrix3& rectification);
void WriteTrajectoryRow(std::ostream& csv, std::ostream& tum,
                        const TrajectoryPoseRow& row,
                        const Matrix3& rectification);

void WriteTrajectoryFiles(const std::filesystem::path& output,
                          const std::string& csv_name,
                          const std::string& tum_name,
                          const std::vector<StereoFrame>& frames,
                          const Matrix3& rectification);
void WriteTrajectoryFiles(const std::filesystem::path& output,
                          const std::string& csv_name,
                          const std::string& tum_name,
                          const std::vector<TrajectoryPoseRow>& rows,
                          const Matrix3& rectification);

void WriteTumFile(const std::filesystem::path& path,
                  const std::vector<TrajectoryPoseRow>& rows,
                  const Matrix3& rectification);

}  // namespace keyframe

#endif  // TIGER_VSLAM_TRAJECTORY_OUTPUT_H_
