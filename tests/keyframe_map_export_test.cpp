#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <opencv2/imgproc.hpp>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "extras/vslam_keyframe_localization/euroc.h"
#include "extras/vslam_keyframe_localization/map_export.h"
#include "extras/vslam_keyframe_localization/observation_contract.h"

namespace {
using keyframe::Camera;
using keyframe::CameraPose;
using keyframe::Landmark;
using keyframe::LoopWords;
using keyframe::MapBundle;
using keyframe::MapKeyframe;
using keyframe::Matrix3;
using keyframe::Relocalizer;
using keyframe::StereoConfig;
using keyframe::StereoFrame;
using keyframe::TrajectoryPoseRow;

void Check(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}

template <class T>
T Read(std::ifstream& input) {
  T value;
  if (!input.read(reinterpret_cast<char*>(&value), sizeof(T)))
    throw std::runtime_error("Truncated map file");
  return value;
}

CameraPose Pose(double x) {
  CameraPose pose;
  pose.rotation = Matrix3::Identity();
  pose.translation = keyframe::Vector3(x, 2, 3);
  return pose;
}

MapBundle MakeBundle() {
  MapBundle bundle;
  bundle.camera = {500, 500, 320, 240, .12};
  bundle.rectification = Matrix3::Identity();
  bundle.poses = {{1000000000, Pose(0), true, "stereo_initialized", 3},
                  {1050000000, Pose(1), false, "tracking", 2}};
  bundle.points = {{0, 0, 5}, {1, 0, 6}, {0, 1, 7}};
  bundle.keyframe_ids = {0};
  MapKeyframe keyframe;
  keyframe.frame_id = 0;
  keyframe.timestamp = 1000000000;
  keyframe.pose = Pose(0);
  keyframe.descriptors = cv::Mat(3, 32, CV_8U, cv::Scalar(7)).clone();
  keyframe.point_ids = {0, 1, 2};
  bundle.keyframes.push_back(std::move(keyframe));
  return bundle;
}

void TestPoseAndCloudExport(const std::filesystem::path& directory) {
  const auto bundle = MakeBundle();
  keyframe::SavePosesAndCloud(bundle, directory);
  std::ifstream tum(directory / "poses.tum");
  std::string line;
  std::getline(tum, line);
  Check(line.rfind("1.000000000 ", 0) == 0, "TUM timestamp prefix");
  std::getline(tum, line);
  Check(line.rfind("1.050000000 ", 0) == 0, "TUM second timestamp");
  Check(!std::getline(tum, line), "TUM row count");

  std::ifstream pcd(directory / "points.pcd", std::ios::binary);
  std::string header;
  while (std::getline(pcd, header))
    if (header == "DATA binary") break;
  Check(header == "DATA binary", "PCD binary header");
  for (int i = 0; i < 3; ++i) {
    const float x = Read<float>(pcd);
    const float y = Read<float>(pcd);
    const float z = Read<float>(pcd);
    Check(std::abs(x - bundle.points[i].x()) < 1e-6 &&
              std::abs(y - bundle.points[i].y()) < 1e-6 &&
              std::abs(z - bundle.points[i].z()) < 1e-6,
          "PCD point payload");
  }
}

void TestDescriptorMapExport(const std::filesystem::path& directory) {
  const auto bundle = MakeBundle();
  const std::vector<LoopWords> bow = {{{11, .5F}, {22, .25F}}};
  keyframe::SaveDescriptorMap(bundle, bow, directory);
  Check(std::filesystem::exists(directory / "keyframes.bin") &&
            std::filesystem::exists(directory / "bow.bin") &&
            std::filesystem::exists(directory / "meta.json"),
        "Descriptor map files");
  std::ifstream meta(directory / "meta.json");
  const std::string text((std::istreambuf_iterator<char>(meta)), {});
  Check(text.find("\"keyframes\":1") != std::string::npos &&
            text.find("\"has_bow\":true") != std::string::npos,
        "Descriptor map metadata");

  std::ifstream keyframes(directory / "keyframes.bin", std::ios::binary);
  Check(Read<uint64_t>(keyframes) == 0x31464b4d41534c56ULL &&
            Read<uint32_t>(keyframes) == 1 && Read<uint32_t>(keyframes) == 1,
        "Keyframe map header");
  Check(Read<int32_t>(keyframes) == 0, "Keyframe ID");
  Check(Read<int64_t>(keyframes) == 1000000000, "Keyframe timestamp");
  for (int i = 0; i < 12; ++i) (void)Read<double>(keyframes);
  Check(Read<int32_t>(keyframes) == 3 && Read<int32_t>(keyframes) == 32 &&
            Read<uint64_t>(keyframes) == 96,
        "Keyframe descriptor shape");
  for (int i = 0; i < 96; ++i)
    Check(Read<unsigned char>(keyframes) == 7, "Keyframe descriptor bytes");
  Check(Read<uint32_t>(keyframes) == 3, "Keyframe point count");
  for (int i = 0; i < 3; ++i)
    Check(Read<int32_t>(keyframes) == i, "Keyframe point id");

  std::ifstream bow_file(directory / "bow.bin", std::ios::binary);
  Check(Read<uint64_t>(bow_file) == 0x3157424d41534c56ULL &&
            Read<uint32_t>(bow_file) == 1 && Read<uint32_t>(bow_file) == 1,
        "BoW map header");
  Check(Read<int32_t>(bow_file) == 0 && Read<uint32_t>(bow_file) == 2,
        "BoW keyframe and word count");
  Check(Read<uint32_t>(bow_file) == 11 && Read<float>(bow_file) == .5F,
        "BoW first word");
  Check(Read<uint32_t>(bow_file) == 22 && Read<float>(bow_file) == .25F,
        "BoW second word");
}

void TestBundleFromRelocalizer() {
  const Camera camera{400, 400, 320, 240, .11};
  cv::Mat image(240, 320, CV_8U);
  cv::RNG random(17);
  random.fill(image, cv::RNG::UNIFORM, 0, 255);
  cv::GaussianBlur(image, image, {3, 3}, .7);
  StereoFrame frame;
  frame.id = 0;
  frame.timestamp = 1000000000;
  frame.keyframe = true;
  frame.pose = Pose(0);
  std::vector<Landmark> points;
  for (int i = 0; i < 40; ++i) {
    const cv::Point2f pixel(30 + (i % 8) * 30, 30 + (i / 8) * 30);
    points.push_back({keyframe::Vector3(pixel.x, pixel.y, 5)});
    frame.observations.push_back({i, pixel, pixel.x - 10, pixel.y, 1});
  }
  Relocalizer relocalizer;
  relocalizer.Remember(image, frame);
  const auto bundle =
      keyframe::BuildMapBundle(camera, Matrix3::Identity(), {frame}, points,
                               {0}, relocalizer, "/tmp/map_vocabulary.fbow");
  Check(bundle->poses.size() == 1 && bundle->points.size() == points.size() &&
            bundle->keyframes.size() == 1 &&
            bundle->keyframes[0].frame_id == 0 &&
            bundle->keyframes[0].descriptors.rows ==
                static_cast<int>(bundle->keyframes[0].point_ids.size()) &&
            bundle->keyframes[0].descriptors.rows > 0,
        "Bundle must export keyframe descriptors and point ids");

  const auto& original = bundle->keyframes[0];
  const int orphan = original.point_ids.front();
  auto pruned_frame = frame;
  pruned_frame.observations.erase(
      std::remove_if(pruned_frame.observations.begin(),
                     pruned_frame.observations.end(),
                     [&](const auto& item) { return item.point == orphan; }),
      pruned_frame.observations.end());
  const auto filtered = keyframe::BuildMapBundle(
      camera, Matrix3::Identity(), {pruned_frame}, points, {0}, relocalizer,
      "/tmp/map_vocabulary.fbow", {}, true);
  const auto& exported = filtered->keyframes[0];
  Check(filtered->points.size() == points.size() &&
            exported.point_ids.size() + 1 == original.point_ids.size() &&
            exported.descriptors.rows + 1 == original.descriptors.rows &&
            cv::norm(exported.descriptors.row(0), original.descriptors.row(1),
                     cv::NORM_INF) == 0,
        "orphan export must keep descriptor rows and point IDs aligned");

  auto model =
      std::make_shared<const keyframe::StereoModelContext>(camera, 640, 480);
  keyframe::ImageGeometrySpec left;
  left.source_model = left.working_model =
      keyframe::MakeCameraModel(model->rig().left().calibration());
  left.calibration_version = left.working_calibration_version =
      model->fingerprint();
  left.processing_version = "raw-map-test";
  auto right = left;
  right.camera_id = right.source_camera_id = 1;
  const auto geometry =
      std::make_shared<const keyframe::StereoObservationGeometry>(
          camera, model, model, keyframe::ImageGeometry(left),
          keyframe::ImageGeometry(right));
  std::vector<StereoFrame> frames{frame};
  frames.push_back(frame);
  frames.back().timestamp = 1050000000;
  frames.back().keyframe = false;
  frames.back().status = "tracking";
  frames.back().pose = Pose(1);
  frames.back().pose.rotation << 0, -1, 0, 1, 0, 0, 0, 0, 1;
  // Exceed the runtime display sample to catch accidentally saving that sample.
  points.resize(6007, Landmark{keyframe::Vector3(1, 2, 7)});
  std::vector<int> keys{0};
  const auto directory =
      std::filesystem::temp_directory_path() / "vslam_map_export_test" / "raw";
  std::filesystem::create_directories(directory);
  const auto vocabulary = directory / "unused.fbow";
  std::ofstream(vocabulary) << "raw capture must not hash this vocabulary\n";
  const auto raw = keyframe::BuildMapBundle(camera, Matrix3::Identity(), frames,
                                            points, keys, relocalizer,
                                            vocabulary.string(), geometry);
  frames[1].pose = Pose(99);
  frames[1].observations.clear();
  frames[1].status = "changed";
  points.back().position.setZero();
  keys.clear();
  Check(raw->geometry == geometry && raw->geometry->workingModel() == model &&
            raw->rectification.isIdentity() && raw->poses.size() == 2 &&
            raw->points.size() == 6007 &&
            raw->keyframe_ids == std::vector<int>{0},
        "Raw bundle must retain calibrated complete snapshot");
  Check(
      raw->poses[1].timestamp == 1050000000 &&
          raw->poses[1].pose.translation.isApprox(keyframe::Vector3(1, 2, 3)) &&
          !raw->poses[1].keyframe && raw->poses[1].status == "tracking" &&
          raw->poses[1].observations == 40 &&
          raw->points.back().isApprox(keyframe::Vector3(1, 2, 7)),
      "Raw snapshot must not alias live frames, landmarks or keys");
  Check(raw->keyframes.empty() && raw->vocabulary_path.empty() &&
            raw->vocabulary_sha256.empty(),
        "Raw snapshot must skip legacy descriptor and vocabulary work");
  keyframe::SavePosesAndCloud(*raw, directory);
  std::ifstream tum(directory / "poses.tum");
  std::string line;
  std::getline(tum, line);
  std::getline(tum, line);
  std::istringstream values(line);
  double timestamp, x, y, z, qx, qy, qz, qw;
  values >> timestamp >> x >> y >> z >> qx >> qy >> qz >> qw;
  Check(values && timestamp == 1.05 && x == -2 && y == 1 && z == -3 &&
            qx == 0 && qy == 0 && std::abs(qz + std::sqrt(.5)) < 1e-12 &&
            std::abs(qw - std::sqrt(.5)) < 1e-12,
        "Raw export must retain physical cam0 center and orientation");
  std::ifstream pcd(directory / "points.pcd", std::ios::binary);
  while (std::getline(pcd, line) && line != "DATA binary") {
  }
  Check(line == "DATA binary", "Raw PCD header missing");
  pcd.seekg((6007 - 1) * 3 * sizeof(float), std::ios::cur);
  Check(Read<float>(pcd) == 1 && Read<float>(pcd) == 2 &&
            Read<float>(pcd) == 7 &&
            pcd.peek() == std::char_traits<char>::eof(),
        "Raw export must save the entire captured cloud");

  auto forbidden = MakeBundle();
  forbidden.geometry = geometry;
  // A missing vocabulary distinguishes model rejection from vocabulary IO.
  forbidden.vocabulary_path = "/missing/raw-map-vocabulary.fbow";
  const auto reject_raw = [](auto action) {
    try {
      action();
    } catch (const std::invalid_argument& error) {
      Check(std::string(error.what()).find("raw") != std::string::npos,
            "Raw map rejection must explain unsupported model pixels");
      return;
    }
    throw std::runtime_error("Raw descriptor operation accepted");
  };
  const auto rejected = directory / "descriptor";
  reject_raw(
      [&] { keyframe::SaveDescriptorMap(forbidden, {{{1, 1.F}}}, rejected); });
  Check(!std::filesystem::exists(rejected),
        "Rejected raw descriptor export created a directory");
  reject_raw([&] { keyframe::ComputeMapBow(forbidden); });
  std::ofstream(directory / "poses.tum") << "preserve existing export\n";
  reject_raw(
      [&] { keyframe::SaveDescriptorMap(forbidden, {{{1, 1.F}}}, directory); });
  std::ifstream preserved(directory / "poses.tum");
  std::getline(preserved, line);
  Check(line == "preserve existing export" &&
            !std::filesystem::exists(directory / "keyframes.bin"),
        "Rejected raw descriptor export wrote files");
}

void TestVocabularyPathPrecedence() {
  StereoConfig config;
  Check(keyframe::ResolveMapVocabularyPath(config) ==
            keyframe::kDefaultMapVocabularyPath,
        "Default map vocabulary");
  config.loop_vocabulary = "/tmp/loop.fbow";
  Check(keyframe::ResolveMapVocabularyPath(config) == "/tmp/loop.fbow",
        "Loop vocabulary fallback");
  config.map_vocabulary = "/tmp/map.fbow";
  Check(keyframe::ResolveMapVocabularyPath(config) == "/tmp/map.fbow",
        "Map vocabulary override");
}
}  // namespace

int main() {
  try {
    const auto directory =
        std::filesystem::temp_directory_path() / "vslam_map_export_test";
    std::filesystem::remove_all(directory);
    TestPoseAndCloudExport(directory);
    TestDescriptorMapExport(directory);
    TestBundleFromRelocalizer();
    TestVocabularyPathPrecedence();
    std::filesystem::remove_all(directory);
    std::cout << "Map export tests passed\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
