#ifndef TIGER_VSLAM_KEYFRAME_OBSERVATION_ARCHIVE_H_
#define TIGER_VSLAM_KEYFRAME_OBSERVATION_ARCHIVE_H_

#include <filesystem>

#include "tiger_vslam/stereo_factor_factory.h"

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
