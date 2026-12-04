#ifndef VSLAM_EXTRAS_STEREO_GRAPH_CORRECTION_H_
#define VSLAM_EXTRAS_STEREO_GRAPH_CORRECTION_H_

#include <vector>

#include "extras/vslam_keyframe_localization/euroc.h"

namespace keyframe {
struct StereoGraphGeometry {
  std::vector<CameraPose> poses;
  std::vector<CameraPose> from_anchors;
  std::vector<int> anchors;
  std::vector<Landmark> points;
};

StereoGraphGeometry PrepareStereoGraphGeometry(
    const std::vector<int>& keyframes, const std::vector<CameraPose>& corrected,
    const std::vector<StereoFrame>& frames, const std::vector<Landmark>& points,
    const std::vector<int>& archived_hosts = {});

void InstallStereoGraphGeometry(const StereoGraphGeometry& geometry,
                                std::vector<StereoFrame>& frames,
                                std::vector<Landmark>& points) noexcept;

// corrected[k] is the optimized world-to-camera pose for keyframes[k].
void ApplyStereoPoseGraphCorrection(const std::vector<int>& keyframes,
                                    const std::vector<CameraPose>& corrected,
                                    std::vector<StereoFrame>& frames,
                                    std::vector<Landmark>& points);
}  // namespace keyframe

#endif
