#include "extras/vslam_keyframe_localization/geometry_correction.h"

#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

namespace keyframe {
namespace {
bool IsValidPose(const CameraPose& pose) {
  return pose.translation.allFinite() && pose.rotation.allFinite() &&
         (pose.rotation.transpose() * pose.rotation - Matrix3::Identity())
                 .norm() <= 1e-6 &&
         std::abs(pose.rotation.determinant() - 1) <= 1e-6;
}

void RequireValidPose(const CameraPose& pose, const char* name) {
  if (!IsValidPose(pose))
    throw std::invalid_argument(std::string("Invalid ") + name + " pose");
}
}  // namespace

GeometryCorrection::GeometryCorrection(MapCoordinateEpoch base_epoch,
                                       std::vector<int> solved_ids,
                                       std::vector<CameraPose> before,
                                       std::vector<CameraPose> after)
    : base_epoch_(base_epoch),
      target_epoch_{base_epoch.session, base_epoch.global_epoch + 1},
      solved_ids_(std::move(solved_ids)) {
  if (base_epoch_.session == 0)
    throw std::invalid_argument("Geometry correction session must be nonzero");
  if (base_epoch_.global_epoch == std::numeric_limits<uint64_t>::max())
    throw std::invalid_argument("Geometry correction epoch cannot advance");
  if (solved_ids_.empty() || before.size() != solved_ids_.size() ||
      after.size() != solved_ids_.size())
    throw std::invalid_argument(
        "Geometry correction arrays must be nonempty and match");
  int previous = -1;
  for (size_t i = 0; i < solved_ids_.size(); ++i) {
    if (solved_ids_[i] < 0 || solved_ids_[i] <= previous)
      throw std::invalid_argument(
          "Solved anchor IDs must be nonnegative and strictly increasing");
    RequireValidPose(before[i], "pre-correction anchor");
    RequireValidPose(after[i], "corrected anchor");
    if (i > 0) {
      const CameraPose delta = Compose(Inverse(before[i]), after[i]);
      RequireValidPose(delta, "solved correction delta");
      solved_deltas_.emplace(solved_ids_[i], delta);
    }
    previous = solved_ids_[i];
  }
  direct_tail_delta_ = Compose(Inverse(before.back()), after.back());
  RequireValidPose(direct_tail_delta_, "direct tail delta");
}

CameraPose GeometryCorrection::CorrectLiveAnchor(int anchor_id,
                                                 const CameraPose& live) const {
  if (anchor_id < 0)
    throw std::invalid_argument("Anchor ID must be nonnegative");
  RequireValidPose(live, "live anchor");
  if (anchor_id == solved_ids_.front()) return live;
  const auto found = solved_deltas_.find(anchor_id);
  CameraPose corrected;
  if (found != solved_deltas_.end()) {
    corrected = Compose(live, found->second);
  } else if (anchor_id <= solved_ids_.back()) {
    throw std::invalid_argument("Anchor ID is missing from solved coverage");
  } else {
    corrected = Compose(live, direct_tail_delta_);
  }
  RequireValidPose(corrected, "corrected live anchor");
  return corrected;
}
}  // namespace keyframe
