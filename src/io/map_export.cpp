#include "extras/vslam_keyframe_localization/map_export.h"

#include <algorithm>
#include <chrono>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <stdexcept>
#include <type_traits>
#include <unordered_set>

#include "extras/vslam_keyframe_localization/aliases.h"
#include "extras/vslam_keyframe_localization/loop_bow.h"
#include "extras/vslam_keyframe_localization/observation_contract.h"

namespace keyframe {
namespace {
constexpr uint64_t kKeyframeMagic = 0x31464b4d41534c56ULL;
constexpr uint64_t kBowMagic = 0x3157424d41534c56ULL;

template <class T>
void Write(std::ostream& out, const T& value) {
  static_assert(std::is_arithmetic<T>::value, "Write arithmetic fields");
  out.write(reinterpret_cast<const char*>(&value), sizeof(T));
}

void WritePose(std::ostream& out, const CameraPose& pose) {
  for (int row = 0; row < 3; ++row)
    for (int col = 0; col < 3; ++col) Write(out, pose.rotation(row, col));
  for (int row = 0; row < 3; ++row) Write(out, pose.translation[row]);
}

std::string CreatedUtc() {
  const std::time_t now = std::time(nullptr);
  std::tm utc{};
  gmtime_r(&now, &utc);
  char buffer[32];
  std::strftime(buffer, sizeof(buffer), "%Y-%m-%dT%H:%M:%SZ", &utc);
  return buffer;
}

std::string ShaIfAvailable(const std::string& path) {
  if (path.empty() || !std::filesystem::is_regular_file(path)) return {};
  return LoopVocabularySha256(path);
}

void WritePcd(const std::filesystem::path& path,
              const std::vector<Vector3>& points) {
  std::ofstream out(path, std::ios::binary);
  if (!out) throw std::runtime_error("Cannot write point cloud");
  out << "# .PCD v0.7 - Point Cloud Data file format\n"
         "VERSION 0.7\n"
         "FIELDS x y z\n"
         "SIZE 4 4 4\n"
         "TYPE F F F\n"
         "COUNT 1 1 1\n"
      << "WIDTH " << points.size() << "\nHEIGHT 1\n"
      << "VIEWPOINT 0 0 0 1 0 0 0\nPOINTS " << points.size()
      << "\nDATA binary\n";
  for (const auto& point : points) {
    const float x = static_cast<float>(point.x());
    const float y = static_cast<float>(point.y());
    const float z = static_cast<float>(point.z());
    out.write(reinterpret_cast<const char*>(&x), sizeof(x));
    out.write(reinterpret_cast<const char*>(&y), sizeof(y));
    out.write(reinterpret_cast<const char*>(&z), sizeof(z));
  }
  out.flush();
  if (!out) throw std::runtime_error("Cannot finish point cloud");
}

void WriteKeyframes(const MapBundle& bundle,
                    const std::filesystem::path& path) {
  std::ofstream out(path, std::ios::binary);
  if (!out) throw std::runtime_error("Cannot write descriptor map");
  Write(out, kKeyframeMagic);
  Write(out, uint32_t{1});
  Write(out, uint32_t{bundle.keyframes.size()});
  for (const auto& keyframe : bundle.keyframes) {
    Write(out, int32_t{keyframe.frame_id});
    Write(out, int64_t{keyframe.timestamp});
    WritePose(out, keyframe.pose);
    const cv::Mat descriptors = keyframe.descriptors.isContinuous()
                                    ? keyframe.descriptors
                                    : keyframe.descriptors.clone();
    Write(out, int32_t{descriptors.rows});
    Write(out, int32_t{descriptors.cols});
    Write(out, uint64_t{descriptors.total() * descriptors.elemSize()});
    if (!descriptors.empty())
      out.write(reinterpret_cast<const char*>(descriptors.data),
                descriptors.total() * descriptors.elemSize());
    Write(out, uint32_t{keyframe.point_ids.size()});
    for (const int point : keyframe.point_ids) Write(out, int32_t{point});
  }
  out.flush();
  if (!out) throw std::runtime_error("Cannot finish descriptor map");
}

void WriteBow(const MapBundle& bundle, const std::vector<LoopWords>& bow,
              const std::filesystem::path& path) {
  std::ofstream out(path, std::ios::binary);
  if (!out) throw std::runtime_error("Cannot write BoW map");
  Write(out, kBowMagic);
  Write(out, uint32_t{1});
  Write(out, uint32_t{bow.size()});
  for (size_t i = 0; i < bow.size(); ++i) {
    Write(out, int32_t{bundle.keyframes[i].frame_id});
    Write(out, uint32_t{bow[i].size()});
    for (const auto& word : bow[i]) {
      Write(out, uint32_t{word.first});
      Write(out, float{word.second});
    }
  }
  out.flush();
  if (!out) throw std::runtime_error("Cannot finish BoW map");
}

void WriteMeta(const MapBundle& bundle, size_t bow_count,
               const std::filesystem::path& path) {
  std::ofstream out(path);
  if (!out) throw std::runtime_error("Cannot write map metadata");
  out << std::setprecision(17)
      << "{\"format\":\"vslam_map\",\"version\":1,\"created_utc\":"
      << std::quoted(CreatedUtc()) << ",\"camera\":{\"fx\":" << bundle.camera.fx
      << ",\"fy\":" << bundle.camera.fy << ",\"cx\":" << bundle.camera.cx
      << ",\"cy\":" << bundle.camera.cy
      << ",\"baseline\":" << bundle.camera.baseline
      << "},\"frames\":" << bundle.poses.size()
      << ",\"points\":" << bundle.points.size()
      << ",\"keyframes\":" << bundle.keyframes.size()
      << ",\"vocabulary_path\":" << std::quoted(bundle.vocabulary_path)
      << ",\"vocabulary_sha256\":" << std::quoted(bundle.vocabulary_sha256)
      << ",\"has_bow\":"
      << (bow_count == bundle.keyframes.size() ? "true" : "false")
      << ",\"files\":{\"poses\":\"poses.tum\",\"points\":\"points.pcd\","
         "\"keyframes\":\"keyframes.bin\",\"bow\":\"bow.bin\"}}\n";
  out.flush();
  if (!out) throw std::runtime_error("Cannot finish map metadata");
}
}  // namespace

std::string ResolveMapVocabularyPath(const StereoConfig& config) {
  if (!config.map_vocabulary.empty()) return config.map_vocabulary;
  if (!config.loop_vocabulary.empty()) return config.loop_vocabulary;
  return kDefaultMapVocabularyPath;
}

std::shared_ptr<const MapBundle> BuildMapBundle(
    const Camera& camera, const Matrix3& rectification,
    const std::vector<StereoFrame>& frames, const std::vector<Landmark>& points,
    const std::vector<int>& keyframes, const Relocalizer& relocalizer,
    const std::string& vocabulary_path,
    std::shared_ptr<const StereoObservationGeometry> geometry,
    bool omit_unobserved_descriptors,
    std::shared_ptr<const AliasRevision> local_aliases,
    SessionId namespace_id) {
  auto bundle = std::make_shared<MapBundle>();
  bundle->namespace_id = namespace_id;
  bundle->camera = camera;
  bundle->rectification = rectification;
  bundle->poses = CaptureTrajectoryPoseRows(frames);
  bundle->points.reserve(points.size());
  for (size_t i = 0; i < points.size(); ++i) {
    const int point = local_aliases ? local_aliases->Canonical(i) : i;
    bundle->points.push_back(points.at(point).position);
  }
  bundle->keyframe_ids = keyframes;
  bundle->geometry = std::move(geometry);
  if (bundle->geometry &&
      bundle->geometry->kind() == StereoFactorKind::kModelPixel)
    return bundle;
  bundle->vocabulary_path = vocabulary_path;
  bundle->vocabulary_sha256 = ShaIfAvailable(vocabulary_path);
  // The final map may be exported inside its writer before owner
  // reconciliation. Use the authoritative frame vectors for this publication
  // boundary.
  std::vector<uint8_t> observed;
  if (omit_unobserved_descriptors) {
    observed.resize(points.size());
    for (const auto& frame : frames)
      for (const auto& item : frame.observations)
        if (item.point >= 0 &&
            static_cast<size_t>(item.point) < observed.size())
          observed[item.point] = true;
  }
  for (const auto& entry : relocalizer.ExportEntries()) {
    if (entry.frame_id < 0 ||
        static_cast<size_t>(entry.frame_id) >= frames.size())
      continue;
    const StereoFrame& frame = frames[entry.frame_id];
    MapKeyframe keyframe;
    keyframe.frame_id = entry.frame_id;
    keyframe.timestamp = frame.timestamp;
    keyframe.pose = frame.pose;
    if (omit_unobserved_descriptors || local_aliases) {
      std::unordered_set<int> emitted;
      for (size_t j = 0; j < entry.point_ids.size(); ++j) {
        const int id = entry.point_ids[j];
        if (id < 0) continue;
        const int point = local_aliases ? local_aliases->Canonical(id) : id;
        if (point < 0 || static_cast<size_t>(point) >= points.size() ||
            (omit_unobserved_descriptors && !observed[point]) ||
            (local_aliases && !emitted.insert(point).second))
          continue;
        keyframe.descriptors.push_back(entry.descriptors.row(j));
        keyframe.point_ids.push_back(point);
      }
      if (keyframe.point_ids.empty()) continue;
    } else {
      keyframe.descriptors = entry.descriptors;
      keyframe.point_ids = entry.point_ids;
    }
    bundle->keyframes.push_back(std::move(keyframe));
  }
  std::sort(bundle->keyframes.begin(), bundle->keyframes.end(),
            [](const MapKeyframe& lhs, const MapKeyframe& rhs) {
              return lhs.frame_id < rhs.frame_id;
            });
  return bundle;
}

std::vector<LoopWords> ComputeMapBow(const MapBundle& bundle) {
  if (bundle.geometry &&
      bundle.geometry->kind() == StereoFactorKind::kModelPixel)
    throw std::invalid_argument(
        "Descriptor maps are unavailable for raw model pixels");
  if (bundle.vocabulary_path.empty() ||
      !std::filesystem::is_regular_file(bundle.vocabulary_path))
    throw std::runtime_error("BoW vocabulary is unavailable: " +
                             bundle.vocabulary_path);
  LoopVocabulary vocabulary(bundle.vocabulary_path);
  std::vector<LoopWords> result;
  result.reserve(bundle.keyframes.size());
  for (const auto& keyframe : bundle.keyframes)
    result.push_back(vocabulary.Transform(keyframe.descriptors));
  return result;
}

void SavePosesAndCloud(const MapBundle& bundle,
                       const std::filesystem::path& directory) {
  std::filesystem::create_directories(directory);
  WriteTumFile(directory / "poses.tum", bundle.poses, bundle.rectification);
  WritePcd(directory / "points.pcd", bundle.points);
}

void SaveDescriptorMap(const MapBundle& bundle,
                       const std::vector<LoopWords>& bow,
                       const std::filesystem::path& directory) {
  if (bundle.geometry &&
      bundle.geometry->kind() == StereoFactorKind::kModelPixel)
    throw std::invalid_argument(
        "Descriptor maps are unavailable for raw model pixels");
  if (bundle.keyframes.empty())
    throw std::runtime_error("Map has no keyframe descriptors");
  if (bow.size() != bundle.keyframes.size())
    throw std::invalid_argument("BoW and keyframe counts differ");
  std::filesystem::create_directories(directory);
  WriteTumFile(directory / "poses.tum", bundle.poses, bundle.rectification);
  WritePcd(directory / "points.pcd", bundle.points);
  WriteKeyframes(bundle, directory / "keyframes.bin");
  WriteBow(bundle, bow, directory / "bow.bin");
  WriteMeta(bundle, bow.size(), directory / "meta.json");
}
}  // namespace keyframe
