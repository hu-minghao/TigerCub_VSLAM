#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "extras/vslam_keyframe_localization/stereo_support.h"

namespace {
using keyframe::Camera;
using keyframe::Landmark;
using keyframe::Observation;
using keyframe::StereoFrame;
using keyframe::StereoSupportLog;
using keyframe::Vector3;

void Check(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}

Observation Measure(int point, const Vector3& world, const StereoFrame& frame,
                    const Camera& camera, double measured_depth) {
  const Vector3 camera_point = frame.pose.Transform(world);
  const double u = camera.fx * camera_point.x() / camera_point.z() + camera.cx;
  const double v = camera.fy * camera_point.y() / camera_point.z() + camera.cy;
  const float disparity =
      static_cast<float>(camera.fx * camera.baseline / measured_depth);
  return {point, cv::Point2f(static_cast<float>(u), static_cast<float>(v)),
          static_cast<float>(u) - disparity};
}

std::vector<std::string> Split(const std::string& line) {
  std::vector<std::string> fields;
  std::stringstream stream(line);
  std::string field;
  while (std::getline(stream, field, ',')) fields.push_back(field);
  return fields;
}

void CheckUnchanged(const StereoFrame& before, const StereoFrame& after) {
  Check(before.id == after.id && before.timestamp == after.timestamp &&
            before.keyframe == after.keyframe &&
            (before.pose.rotation - after.pose.rotation).norm() == 0 &&
            (before.pose.translation - after.pose.translation).norm() == 0 &&
            before.observations.size() == after.observations.size(),
        "Support logging must preserve frame identity, pose, and observations");
  for (size_t index = 0; index < before.observations.size(); ++index) {
    const Observation& a = before.observations[index];
    const Observation& b = after.observations[index];
    Check(a.point == b.point && a.pixel.x == b.pixel.x &&
              a.pixel.y == b.pixel.y && a.right == b.right &&
              a.right_y == b.right_y && a.weight == b.weight,
          "Support logging must preserve every observation field");
  }
}

void SupportClassificationAndPurity(const std::filesystem::path& output) {
  const Camera camera{350, 350, 320, 240, .1};
  const double near_depth = 35 * camera.baseline;
  StereoFrame frame;
  frame.id = 9;
  frame.timestamp = 123456789;
  frame.keyframe = true;
  frame.pose.translation.z() = -1;
  std::vector<Landmark> points{{Vector3(0, 0, 2)},
                               {Vector3(0, 0, 4)},
                               {Vector3(0, 0, 7)},
                               {Vector3(0, 0, 4)}};
  frame.observations = {
      Measure(0, points[0].position, frame, camera, 2),
      Measure(1, points[1].position, frame, camera, near_depth),
      Measure(2, points[2].position, frame, camera, 7),
      {-1, cv::Point2f(10, 20), -1},
      {99, cv::Point2f(320, 240), 320}};
  const Observation added_near =
      Measure(0, points[0].position, frame, camera, 1.75);
  const Observation added_far =
      Measure(2, points[2].position, frame, camera, 7);
  const auto original_frame = frame;
  const auto original_points = points;

  {
    StereoSupportLog log(camera, output);
    const auto before_record = frame;
    log.Record(frame, points, 5, 4, true, false);
    CheckUnchanged(before_record, frame);
    frame.observations.push_back(added_near);
    frame.observations.push_back(added_far);
    const auto before_second_record = frame;
    log.Record(frame, points, 5, 4, false, false, true);
    CheckUnchanged(before_second_record, frame);
  }

  Check(frame.pose.translation == original_frame.pose.translation &&
            frame.observations.size() == original_frame.observations.size() + 2,
        "Support logging must not alter the frame or its pose");
  for (size_t i = 0; i < points.size(); ++i)
    Check((points[i].position - original_points[i].position).norm() == 0,
          "Support logging must not alter landmarks");

  std::ifstream input(output);
  Check(input.good(), "Support diagnostics must produce a readable CSV");
  std::string header, first, second;
  std::getline(input, header);
  std::getline(input, first);
  std::getline(input, second);
  Check(Split(header).size() == 22 && Split(first).size() == 22 &&
            Split(second).size() == 22,
        "Every support row must have the fixed 22-column schema");
  const auto fields = Split(first);
  Check(fields[0] == "9" && fields[1] == "123456789" && fields[2] == "1" &&
            fields[3] == "0" && fields[4] == "1" && fields[5] == "0" &&
            fields[6] == "4" && fields[7] == "5",
        "Frame metadata and original prefix size must be recorded");
  Check(fields[8] == "1" && fields[9] == "2" && fields[10] == "1" &&
            fields[11] == "1" && fields[12] == "2",
        "Depth bins must separate near, boundary, far, mono, and map-near");
  Check(fields[13] == "5" && fields[14] == "10" && fields[15] == "10",
        "Disparity quantiles must use floor(q*(N-1))");
  Check(
      std::isfinite(std::stod(fields[16])) && fields[17] == "0" &&
          fields[18] == "0" && fields[19] == "0",
      "The pre-add row must report finite reprojection error and no additions");
  const auto suffix = Split(second);
  Check(suffix[4] == "0" && suffix[5] == "0" && suffix[21] == "1",
        "A near-trigger row must set due_near without gap or low-count flags");
  Check(suffix[7] == "5" && suffix[17] == "2" && suffix[18] == "1" &&
            suffix[19] == "1",
        "Only actual post-prefix observations count as additions");
  Check(std::stod(fields[20]) == near_depth,
        "The near-depth boundary must be 35 times the stereo baseline");
  Check(fields[21] == "0" && Split(second)[21] == "1",
        "Near-trigger diagnostics must append a truthful due_near marker");
}

void EmptyAndInvalidDepthRows(const std::filesystem::path& output) {
  const Camera camera{350, 350, 320, 240, .1};
  StereoFrame empty;
  empty.id = 0;
  std::vector<Landmark> points;
  {
    StereoSupportLog log(camera, output);
    log.Record(empty, points, 0, 0, false, false);
    StereoFrame invalid;
    invalid.id = 1;
    invalid.observations.push_back(
        {-1, cv::Point2f(1, 1), std::numeric_limits<float>::quiet_NaN()});
    log.Record(invalid, points, 1, 1, false, false);
    StereoFrame infinite;
    infinite.id = 2;
    infinite.observations.push_back(
        {-1, cv::Point2f(1, 1), std::numeric_limits<float>::infinity()});
    log.Record(infinite, points, 1, 2, false, false);
    StereoFrame one;
    one.id = 3;
    one.observations.push_back({-1, cv::Point2f(1, 1), 1});
    log.Record(one, points, 1, 3, false, false);
    StereoFrame single;
    single.id = 4;
    single.observations.push_back({-1, cv::Point2f(10, 10), 5});
    log.Record(single, points, 1, 4, false, false);
  }
  std::ifstream input(output);
  std::string line;
  std::getline(input, line);
  std::getline(input, line);
  const auto empty_fields = Split(line);
  Check(empty_fields[13].empty() && empty_fields[14].empty() &&
            empty_fields[15].empty() && empty_fields[16].empty(),
        "Empty support statistics must be emitted as empty CSV fields");
  std::getline(input, line);
  const auto invalid_fields = Split(line);
  Check(invalid_fields[10] == "0" && invalid_fields[11] == "1" &&
            invalid_fields[13].empty(),
        "NaN right coordinates must be counted as invalid stereo");
  std::getline(input, line);
  const auto infinite_fields = Split(line);
  Check(infinite_fields[11] == "1" && infinite_fields[13].empty(),
        "Infinite right coordinates must be counted as invalid stereo");
  std::getline(input, line);
  const auto one_fields = Split(line);
  Check(one_fields[13] == "" && one_fields[14] == "" && one_fields[15] == "",
        "Non-positive disparity must not enter quantiles");
  std::getline(input, line);
  const auto single_fields = Split(line);
  Check(single_fields[13] == "5" && single_fields[14] == "5" &&
            single_fields[15] == "5",
        "A single valid disparity must define all three quantiles");
}

void RejectBadPrefixAndOutput(const std::filesystem::path& csv_path) {
  const Camera camera{350, 350, 320, 240, .1};
  StereoFrame frame;
  frame.observations.push_back({-1, cv::Point2f(1, 2), -1});
  std::vector<Landmark> points;
  StereoSupportLog log(camera, csv_path);
  bool rejected_prefix = false;
  try {
    log.Record(frame, points, 2, 0, false, false);
  } catch (const std::invalid_argument&) {
    rejected_prefix = true;
  }
  Check(rejected_prefix,
        "A prefix longer than the observation list is invalid");

  bool rejected_output = false;
  try {
    StereoSupportLog bad(camera,
                         csv_path.parent_path() / "missing" / "support.csv");
  } catch (const std::runtime_error&) {
    rejected_output = true;
  }
  Check(rejected_output, "An unwritable support CSV path must fail clearly");
}
}  // namespace

int main(int argc, char** argv) {
  try {
    if (argc != 2) throw std::runtime_error("Expected one CSV output path");
    const std::filesystem::path path(argv[1]);
    std::filesystem::create_directories(path.parent_path());
    SupportClassificationAndPurity(path);
    EmptyAndInvalidDepthRows(path);
    RejectBadPrefixAndOutput(path);
    std::cout << "Stereo support diagnostics checks passed\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
