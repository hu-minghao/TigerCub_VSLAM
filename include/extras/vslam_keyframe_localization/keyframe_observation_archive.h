#ifndef VSLAM_KEYFRAME_KEYFRAME_OBSERVATION_ARCHIVE_H_
#define VSLAM_KEYFRAME_KEYFRAME_OBSERVATION_ARCHIVE_H_

#include <filesystem>

#include "extras/vslam_keyframe_localization/stereo_factor_factory.h"

namespace keyframe {
std::filesystem::path CreateKeyframeObservationArchive(
    const std::filesystem::path& root);
bool ArchiveKeyframeObservations(const std::filesystem::path& directory,
                                 SessionId session, const StereoFrame& frame,
                                 const StereoFactorFactory& factory);
std::vector<Observation> LoadKeyframeObservations(
    const std::filesystem::path& directory, SessionId session, int frame,
    int64_t timestamp, size_t max_observations,
    const StereoFactorFactory& factory);
}  // namespace keyframe

#endif
