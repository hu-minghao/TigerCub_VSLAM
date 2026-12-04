#ifndef VSLAM_KEYFRAME_LANDMARK_QUALITY_REPORT_H_
#define VSLAM_KEYFRAME_LANDMARK_QUALITY_REPORT_H_

#include <array>
#include <map>

#include "extras/vslam_keyframe_localization/landmark_manager.h"
#include "extras/vslam_keyframe_localization/landmark_quality.h"

namespace keyframe {
struct LandmarkSupport {
  size_t frames = 0, keyframes = 0;
  int first_frame = -1, last_frame = -1;
  int first_keyframe = -1, last_keyframe = -1;
};
struct LandmarkQualityRow {
  int canonical = -1;
  LandmarkSupport raw, merged;
  std::string hint;
  LandmarkState group_support_state = LandmarkState::kCandidate;
  LandmarkQuality birth, current;
  int reference_frame = -1;
};
struct LandmarkQualityReport {
  std::vector<LandmarkQualityRow> rows;
  size_t canonical_points = 0, scanned_frames = 0, scanned_observations = 0;
  size_t birth_evaluations = 0, reference_evaluations = 0;
  std::map<std::string, size_t> sources, hints, birth_reasons, current_reasons;
  // Six finite bins followed by unavailable.
  std::array<size_t, 7> birth_histogram{}, current_histogram{};
  std::map<std::string, size_t> group_support_states;
  size_t birth_weak_depth = 0, current_weak_depth = 0;
  size_t temporary_payload_bytes = 0, temporary_capacity_bytes = 0;
  double diagnostics_ms = 0;
};
LandmarkQualityReport BuildLandmarkQualityReport(
    const LandmarkOriginSnapshot& origins,
    const std::vector<StereoFrame>& frames, const std::vector<Landmark>& points,
    const StereoFactorFactory& factory,
    const std::function<int(int)>& canonicalize = {},
    const std::function<void()>& checkpoint = {}, int active_window_start = -1);
void WriteLandmarkQualityReport(
    const std::filesystem::path& output, bool profile,
    const LandmarkOriginSnapshot& origins,
    const std::vector<StereoFrame>& frames, const std::vector<Landmark>& points,
    const StereoFactorFactory& factory,
    const std::function<int(int)>& canonicalize = {},
    const std::function<void()>& checkpoint = {}, int active_window_start = -1);
}  // namespace keyframe
#endif
