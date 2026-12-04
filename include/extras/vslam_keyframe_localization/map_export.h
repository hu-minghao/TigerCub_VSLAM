#ifndef VSLAM_EXTRAS_MAP_EXPORT_H_
#define VSLAM_EXTRAS_MAP_EXPORT_H_

#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

#include "extras/vslam_keyframe_localization/euroc.h"
#include "extras/vslam_keyframe_localization/loop_bow.h"
#include "extras/vslam_keyframe_localization/observation_contract.h"
#include "extras/vslam_keyframe_localization/trajectory_output.h"

namespace keyframe {
class StereoObservationGeometry;

inline constexpr const char* kDefaultMapVocabularyPath =
    "data/vocabulary/orb_vocab.fbow";

struct MapKeyframe {
  int frame_id = -1;
  int64_t timestamp = 0;
  CameraPose pose;
  cv::Mat descriptors;
  std::vector<int> point_ids;
};

struct MapBundle {
  Camera camera;
  Matrix3 rectification = Matrix3::Identity();
  std::vector<TrajectoryPoseRow> poses;
  std::vector<Vector3> points;
  std::vector<int> keyframe_ids;
  std::vector<MapKeyframe> keyframes;
  std::string vocabulary_path;
  std::string vocabulary_sha256;
  SessionId namespace_id = 0;
  std::shared_ptr<const StereoObservationGeometry> geometry = {};
};

class AliasRevision;
std::string ResolveMapVocabularyPath(const StereoConfig& config);

std::shared_ptr<const MapBundle> BuildMapBundle(
    const Camera& camera, const Matrix3& rectification,
    const std::vector<StereoFrame>& frames, const std::vector<Landmark>& points,
    const std::vector<int>& keyframes, const Relocalizer& relocalizer,
    const std::string& vocabulary_path,
    std::shared_ptr<const StereoObservationGeometry> geometry = {},
    bool omit_unobserved_descriptors = false,
    std::shared_ptr<const AliasRevision> local_aliases = {},
    SessionId namespace_id = 0);

std::vector<LoopWords> ComputeMapBow(const MapBundle& bundle);

void SavePosesAndCloud(const MapBundle& bundle,
                       const std::filesystem::path& directory);

void SaveDescriptorMap(const MapBundle& bundle,
                       const std::vector<LoopWords>& bow,
                       const std::filesystem::path& directory);

}  // namespace keyframe

#endif  // VSLAM_EXTRAS_MAP_EXPORT_H_
