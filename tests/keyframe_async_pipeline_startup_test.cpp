#include <Eigen/Geometry>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "extras/vslam_keyframe_localization/euroc.h"
#include "extras/vslam_keyframe_localization/loop_bow.h"
#include "extras/vslam_keyframe_localization/loop_features.h"
#include "extras/vslam_keyframe_localization/runtime_data.h"
#include "extras/vslam_keyframe_localization/stereo_pipeline_config.h"
#include "extras/vslam_keyframe_localization/trajectory_output.h"

namespace {
void Check(bool condition, const std::string& message) {
  if (!condition) throw std::runtime_error(message);
}

void TestVocabularyStartup(const std::filesystem::path& output) {
  keyframe::StereoConfig config;
  config.loop_vocabulary = output / "missing.fbow";
  const auto run = output / "invalid-vocabulary";
  std::string error;
  try {
    keyframe::ProcessEuroc(output / "missing-dataset", run, config);
  } catch (const std::exception& failure) {
    error = failure.what();
  }
  Check(error.find("missing-dataset") == std::string::npos &&
            (error.find("FBoW") != std::string::npos ||
             error.find("vocabulary") != std::string::npos),
        "Vocabulary preflight must run before opening the dataset");
  Check(!std::filesystem::exists(run),
        "Invalid vocabulary must not create a live run");
}

void TestSharedPhysicalCameraTrajectoryOutput(
    const std::filesystem::path& output) {
  keyframe::StereoFrame frame;
  frame.id = 0;
  frame.timestamp = 1234567890;
  frame.pose.rotation =
      Eigen::AngleAxisd(.4, keyframe::Vector3::UnitZ()).toRotationMatrix();
  frame.pose.translation = keyframe::Vector3(1.0, -2.0, .5);
  std::vector<keyframe::StereoFrame> frames{frame};
  const keyframe::Matrix3 rectification =
      Eigen::AngleAxisd(-.2, keyframe::Vector3::UnitY()).toRotationMatrix();
  keyframe::WriteTrajectoryFiles(output, "progress.csv", "progress.tum", frames,
                                 rectification);
  keyframe::WriteTrajectoryFiles(output, "before_graph.csv", "before_graph.tum",
                                 frames, rectification);

  std::ifstream csv(output / "before_graph.csv");
  std::string header, row;
  std::getline(csv, header);
  std::getline(csv, row);
  Check(header ==
            "timestamp_ns,tx,ty,tz,qx,qy,qz,qw,valid,keyframe,status,"
            "observations",
        "Graph-prefix CSV must keep the ordinary trajectory header");
  std::istringstream values(row);
  std::string cell;
  std::vector<double> columns;
  for (int i = 0; i < 8; ++i) {
    std::getline(values, cell, ',');
    columns.push_back(std::stod(cell));
  }
  const Eigen::Quaterniond expected(frame.pose.rotation.transpose() *
                                    rectification);
  Check(std::abs(columns[4] - expected.x()) < 1e-14 &&
            std::abs(columns[5] - expected.y()) < 1e-14 &&
            std::abs(columns[6] - expected.z()) < 1e-14 &&
            std::abs(columns[7] - expected.w()) < 1e-14,
        "Trajectory writer must export physical cam0 orientation");
  std::ifstream regular(output / "progress.csv");
  std::getline(regular, header);
  std::getline(regular, row);
  Check(row.find("1234567890,") == 0,
        "Regular and graph-prefix trajectories must share timestamps");
}

void TestLiveAsyncPipeline(const std::filesystem::path& output,
                           const std::filesystem::path& dataset,
                           const std::filesystem::path& vocabulary) {
  if (dataset.empty() || !keyframe::LoopVocabulary::Available()) return;
  keyframe::StereoConfig config;
  config.loop_vocabulary = vocabulary;
  config.max_frames = 3;
  config.keyframe_gap = 1;
  const auto resolved = keyframe::ValidateStereoPipelineConfig(config);
  Check(resolved.defer_local_ba,
        "Asynchronous loop closure must schedule sparse local BA");
  keyframe::EurocReader reader(dataset);
  const auto images = reader.Read(0);
  keyframe::StereoFrame frame;
  frame.id = 0;
  frame.timestamp = reader.timestamps().front();
  const auto features =
      keyframe::ExtractLoopFeatures(reader.camera(), images, frame, 0);
  Check(features.descriptors.rows > 0,
        "Selected EuRoC image must produce real ORB descriptors");
  keyframe::LoopVocabulary bow(resolved.loop_vocabulary);
  const auto words = bow.Transform(features.descriptors);
  Check(!words.empty() && keyframe::LoopVocabulary::Score(words, words) > 0,
        "Selected EuRoC descriptors must score with the fixed vocabulary");

  keyframe::ProcessEuroc(dataset, output, config);
  std::ifstream summary(output / "async_summary.json");
  const std::string text((std::istreambuf_iterator<char>(summary)), {});
  Check(text.find("\"input_tasks\":3") != std::string::npos &&
            text.find("\"processed_tasks\":3") != std::string::npos &&
            text.find("\"failed_tasks\":0") != std::string::npos,
        "Live mapping must start and drain every loop task");
}
}  // namespace

int main(int argc, char** argv) {
  try {
    const std::filesystem::path output =
        argc > 1 ? argv[1] : "async_pipeline_startup_test";
    std::filesystem::remove_all(output);
    std::filesystem::create_directories(output);
    TestVocabularyStartup(output);
    TestSharedPhysicalCameraTrajectoryOutput(output);
    TestLiveAsyncPipeline(output / "live", argc > 2 ? argv[2] : "",
                          argc > 3 ? argv[3] : "");
    std::cout << "Asynchronous loop pipeline startup tests passed\n";
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
  return 0;
}
