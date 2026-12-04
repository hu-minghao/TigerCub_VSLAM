#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "extras/vslam_keyframe_localization/local_mapping_types.h"
#include "extras/vslam_keyframe_localization/online_odometry.h"

namespace keyframe {
namespace {
void Check(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}

template <typename Function>
void Throws(Function&& function, const char* message) {
  try {
    function();
  } catch (const std::runtime_error&) {
    return;
  }
  throw std::runtime_error(message);
}

CameraPose Pose(double angle, const Vector3& translation) {
  CameraPose pose;
  pose.rotation = Eigen::AngleAxisd(angle, Vector3(0, 0, 1)).toRotationMatrix();
  pose.translation = translation;
  return pose;
}

CameraPose Pose3D(const Vector3& axis, double angle,
                  const Vector3& translation) {
  CameraPose pose;
  pose.rotation =
      Eigen::AngleAxisd(angle, axis.normalized()).toRotationMatrix();
  pose.translation = translation;
  return pose;
}

double PoseError(const CameraPose& first, const CameraPose& second) {
  return (first.translation - second.translation).norm() +
         (first.rotation - second.rotation).norm();
}

std::vector<std::string> ReadLines(const std::filesystem::path& path) {
  std::ifstream input(path);
  std::vector<std::string> lines;
  std::string line;
  while (std::getline(input, line)) lines.push_back(line);
  return lines;
}

void CheckTrajectoryRowPose(const std::string& row,
                            const CameraPose& expected) {
  std::stringstream input(row);
  std::string field;
  std::vector<double> values;
  size_t column = 0;
  while (std::getline(input, field, ',')) {
    if (column >= 1 && column <= 7) values.push_back(std::stod(field));
    ++column;
  }
  Check(values.size() == 7, "Trajectory row must contain a pose");
  const Vector3 position(values[0], values[1], values[2]);
  const Eigen::Quaterniond orientation(values[6], values[3], values[4],
                                       values[5]);
  const Eigen::Quaterniond expected_orientation(expected.rotation.transpose());
  Check((position - expected.Center()).norm() < 1e-12,
        "Trajectory row must contain the bridged camera position");
  Check((orientation.coeffs() - expected_orientation.coeffs()).norm() < 1e-12,
        "Trajectory row must contain the bridged camera orientation");
}

void RebaseIsContinuousForNoncommutingPoses() {
  OnlineOdometryBridge bridge;
  const CameraPose before = Pose(.7, Vector3(1, 2, 3));
  const CameraPose after = Pose(-.3, Vector3(-2, 4, 1));
  const CameraPose odometry_before = bridge.Pose(before);
  bridge.Rebase(before, after);
  Check(PoseError(bridge.Pose(after), odometry_before) < 1e-10,
        "Rebase must preserve the reference output pose");
  const CameraPose moved = Pose(1.1, Vector3(3, -1, 2));
  const CameraPose first = bridge.Pose(moved);
  Check(PoseError(bridge.Pose(moved), first) < 1e-12,
        "Pose must not update bridge state");
  const CameraPose second_before = bridge.Pose(after);
  const CameraPose second_after = Pose(.2, Vector3(-5, 3, 2));
  bridge.Rebase(after, second_after);
  Check(PoseError(bridge.Pose(second_after), second_before) < 1e-10,
        "Repeated noncommuting rebases must remain continuous");
}

void WritesStableRowsAndRejectsRepeatedFrames() {
  const auto output = std::filesystem::temp_directory_path() /
                      "keyframe_online_odometry_log_test";
  std::filesystem::remove_all(output);
  OnlineOdometryLog log(output, Matrix3::Identity());
  StereoFrame frame;
  frame.id = 0;
  frame.timestamp = 1234567890;
  frame.status = "stereo_initialized";
  const auto append = [&](uint64_t epoch) {
    log.Append(frame, CameraPose{},
               MakeOnlinePoseSample(frame, CameraPose{},
                                    Eigen::Matrix4d::Identity(), {}, epoch));
  };
  append(0);
  frame.id = 1;
  frame.timestamp += 10;
  append(4);
  const auto csv_path = output / "online_odometry.csv";
  std::ifstream before_finish(csv_path);
  const std::string rows_before((std::istreambuf_iterator<char>(before_finish)),
                                {});
  Check(std::count(rows_before.begin(), rows_before.end(), '\n') == 3,
        "Each append must flush exactly one trajectory row");
  Throws([&] { append(4); }, "Repeated frame id must be rejected");
  frame.id = 2;
  frame.timestamp -= 5;
  Throws([&] { append(4); }, "Nonincreasing timestamps must be rejected");
  log.Finish();
  std::ifstream csv(csv_path), tum(output / "online_odometry.tum"),
      state(output / "online_odometry_state.csv");
  Check(csv.peek() != std::ifstream::traits_type::eof(), "CSV must be written");
  Check(tum.peek() != std::ifstream::traits_type::eof(), "TUM must be written");
  Check(state.peek() != std::ifstream::traits_type::eof(),
        "State sidecar must be written");
  std::ifstream after_finish(csv_path);
  const std::string rows_after((std::istreambuf_iterator<char>(after_finish)),
                               {});
  Check(rows_after == rows_before,
        "Finish must not rewrite or append trajectory rows");
  Throws([&] { append(4); }, "Append after Finish must be rejected");
  std::filesystem::remove_all(output);
}

void AcceptedCorrectionsAtBoundaryPreservePublishedOdometry() {
  const auto output = std::filesystem::temp_directory_path() /
                      "keyframe_online_odometry_boundary_test";
  std::filesystem::remove_all(output);
  OnlineOdometryBridge bridge;
  OnlineOdometryLog log(output, Matrix3::Identity());
  std::vector<StereoFrame> frames(2);
  frames[0].id = 0;
  frames[0].timestamp = 2000000000;
  frames[0].pose = Pose3D(Vector3(1, 2, -1), .7, Vector3(1, -2, 3));
  frames[1].id = 1;
  frames[1].timestamp = 2010000000;
  const CameraPose local_motion =
      Pose3D(Vector3(-2, 1, 3), .16, Vector3(.4, -.2, .1));
  frames[1].pose = Compose(frames[0].pose, local_motion);
  const CameraPose first_output_pose = bridge.Pose(frames[0].pose);
  const CameraPose expected_second_output_pose = bridge.Pose(frames[1].pose);
  const auto append = [&](const StereoFrame& frame, const CameraPose& odom,
                          uint64_t epoch) {
    log.Append(frame, odom,
               MakeOnlinePoseSample(frame, odom, Eigen::Matrix4d::Identity(),
                                    {}, epoch));
  };
  append(frames[0], first_output_pose, 0);
  const auto csv_path = output / "online_odometry.csv";
  const std::vector<std::string> first_output_rows = ReadLines(csv_path);
  const auto first_pose_rows = ReadLines(output / "online_poses.csv");

  uint64_t epoch = 0;
  const CameraPose correction_one =
      Pose3D(Vector3(0, 1, 2), -.43, Vector3(-3, .7, 1));
  Check(ApplyOnlineCorrectionAtBoundary(bridge, frames, size_t{0}, epoch,
                                        [&] {
                                          for (auto& frame : frames)
                                            frame.pose = Compose(
                                                frame.pose, correction_one);
                                          return std::optional<uint64_t>(1);
                                        }),
        "Accepted correction must be reported at the boundary");
  Check(epoch == 1 &&
            PoseError(bridge.Pose(frames[0].pose), first_output_pose) < 1e-10,
        "Accepted correction must preserve the last published pose and epoch");

  const CameraPose after_first_correction = bridge.Pose(frames[0].pose);
  Check(!ApplyOnlineCorrectionAtBoundary(
            bridge, frames, size_t{0}, epoch,
            [] { return std::optional<uint64_t>{}; }),
        "Rejected correction must not be reported as applied");
  Check(epoch == 1 && PoseError(bridge.Pose(frames[0].pose),
                                after_first_correction) < 1e-12,
        "Rejected correction must leave bridge and epoch unchanged");

  const CameraPose correction_two =
      Pose3D(Vector3(2, -1, 1), .31, Vector3(.5, 2, -1));
  Check(ApplyOnlineCorrectionAtBoundary(bridge, frames, size_t{0}, epoch,
                                        [&] {
                                          for (auto& frame : frames)
                                            frame.pose = Compose(
                                                frame.pose, correction_two);
                                          return std::optional<uint64_t>(2);
                                        }),
        "A second accepted correction must be applied");
  Check(epoch == 2 &&
            PoseError(bridge.Pose(frames[0].pose), first_output_pose) < 1e-10,
        "Repeated corrections must preserve the published reference row");

  const CameraPose second_output_pose = bridge.Pose(frames[1].pose);
  Check(PoseError(second_output_pose, expected_second_output_pose) < 1e-10,
        "Common right corrections must preserve independently captured motion");
  Check(PoseError(second_output_pose, first_output_pose) > 1e-3,
        "The preserved local frame motion must be nonzero");
  append(frames[1], second_output_pose, epoch);
  log.Finish();
  const std::vector<std::string> final_rows = ReadLines(csv_path);
  Check(final_rows.size() == 3 &&
            final_rows.front() == first_output_rows.front() &&
            final_rows[1] == first_output_rows[1],
        "A later correction must not rewrite already emitted trajectory rows");
  CheckTrajectoryRowPose(final_rows[2], second_output_pose);
  const auto pose_rows = ReadLines(output / "online_poses.csv");
  Check(pose_rows.size() == 3 && pose_rows[1] == first_pose_rows[1] &&
            pose_rows[2].find("1,2010000000,2,0,0,0,2,") == 0,
        "Later corrections must preserve old paired pose rows and publish the "
        "new epoch");
  const std::vector<std::string> state_rows =
      ReadLines(output / "online_odometry_state.csv");
  Check(state_rows.size() == 3 && state_rows[1] == "0,2000000000,1,0" &&
            state_rows[2] == "1,2010000000,2,2",
        "Online rows must carry the accepted global epoch");

  OnlineOdometryBridge first_frame_bridge;
  std::vector<StereoFrame> no_published_frames;
  uint64_t first_frame_epoch = 0;
  Check(ApplyOnlineCorrectionAtBoundary(
            first_frame_bridge, no_published_frames, std::nullopt,
            first_frame_epoch, [] { return std::optional<uint64_t>(7); }) &&
            first_frame_epoch == 7,
        "An accepted first-frame correction must update epoch without a "
        "reference");
  Check(PoseError(first_frame_bridge.Pose(frames[0].pose), frames[0].pose) <
            1e-12,
        "A correction without a published frame must not rebase the bridge");
  std::filesystem::remove_all(output);
}

void PublishesCalibratedBodyAndReferenceCorrection() {
  StereoFrame frame;
  frame.id = 4;
  frame.timestamp = 2020000000;
  frame.pose = Pose3D(Vector3(1, 2, -1), .7, Vector3(1, -2, 3));
  const CameraPose calibration =
      Pose3D(Vector3(3, 1, 2), .27, Vector3(-1, .5, .2));
  Eigen::Matrix4d body_from_left = Eigen::Matrix4d::Identity();
  body_from_left.topLeftCorner<3, 3>() = calibration.rotation;
  body_from_left.topRightCorner<3, 1>() = calibration.translation;
  LocalMapToken token;
  token.session = 7;
  token.revision = 11;
  token.geometry_generation = 9;
  OnlineOdometryBridge bridge;
  const auto before = MakeOnlinePoseSample(frame, bridge.Pose(frame.pose),
                                           body_from_left, token, 0);
  const auto before_pose = frame.pose;
  frame.pose = Pose3D(Vector3(0, 1, 2), -.43, Vector3(-3, .7, 1));
  bridge.Rebase(before_pose, frame.pose);
  const auto after = MakeOnlinePoseSample(frame, bridge.Pose(frame.pose),
                                          body_from_left, token, 1);
  Check(after.frame == 4 && after.timestamp_ns == 2020000000 &&
            after.frontend_seq == 5 && after.session == 7 &&
            after.map_revision == 11 && after.geometry_generation == 9 &&
            after.global_epoch == 1,
        "Published pose must identify the input and committed map version");
  const Vector3 body_point(.3, -.9, 1.7);
  const Vector3 camera_point =
      calibration.rotation.transpose() * (body_point - calibration.translation);
  const Vector3 map_point =
      frame.pose.rotation.transpose() * (camera_point - frame.pose.translation);
  Check(after.map_from_body.Transform(body_point).isApprox(map_point, 1e-10),
        "Map pose must apply the calibrated working-camera extrinsic");
  Check(PoseError(before.map_from_odom, CameraPose{}) < 1e-10 &&
            PoseError(after.odom_from_body, before.odom_from_body) < 1e-10 &&
            PoseError(after.map_from_body, before.map_from_body) > 1e-3 &&
            PoseError(Compose(after.map_from_odom, after.odom_from_body),
                      after.map_from_body) < 1e-10,
        "A rebase must preserve reference odom and update map alignment");
}

void DistinctPublishedReferenceDrivesNonrigidCorrection() {
  OnlineOdometryBridge bridge;
  std::vector<StereoFrame> frames(2);
  frames[0].id = 0;
  frames[0].pose = CameraPose{};
  frames[1].id = 1;
  frames[1].pose = Pose3D(Vector3(1, -2, 3), .48, Vector3(.7, -1.2, 2.1));
  const CameraPose before_current = frames[1].pose;
  const CameraPose correction_reference =
      Pose3D(Vector3(-1, 3, 2), -.37, Vector3(-2, .3, 1.4));
  const CameraPose correction_current =
      Pose3D(Vector3(2, 1, -3), .29, Vector3(.5, -1.7, -.4));
  const std::optional<size_t> published_index =
      PreviousPublishedFrameIndex(frames[1].id);
  Check(published_index && *published_index == 0 && *published_index != 1,
        "Correction must reference the previous published frame");

  uint64_t epoch = 0;
  Check(ApplyOnlineCorrectionAtBoundary(
            bridge, frames, published_index, epoch,
            [&] {
              frames[0].pose = Compose(frames[0].pose, correction_reference);
              frames[1].pose = Compose(frames[1].pose, correction_current);
              return std::optional<uint64_t>(1);
            }),
        "Nonrigid accepted correction must be applied");
  const CameraPose expected_online_pose =
      Compose(before_current,
              Compose(correction_current, Inverse(correction_reference)));
  const CameraPose actual_online_pose = bridge.Pose(frames[1].pose);
  Check(
      PoseError(actual_online_pose, expected_online_pose) < 1e-10,
      "Nonrigid correction must match the independent reference-frame oracle");

  const CameraPose after_current = Compose(before_current, correction_current);
  const CameraPose wrong_current_h =
      Compose(Inverse(after_current), before_current);
  const CameraPose wrong_current_reference_pose =
      Compose(after_current, wrong_current_h);
  Check(PoseError(wrong_current_reference_pose, expected_online_pose) > 1e-3,
        "Using the newly appended current frame as reference must differ");
}

}  // namespace
}  // namespace keyframe

int main() {
  keyframe::RebaseIsContinuousForNoncommutingPoses();
  keyframe::WritesStableRowsAndRejectsRepeatedFrames();
  keyframe::AcceptedCorrectionsAtBoundaryPreservePublishedOdometry();
  keyframe::PublishesCalibratedBodyAndReferenceCorrection();
  keyframe::DistinctPublishedReferenceDrivesNonrigidCorrection();
}
