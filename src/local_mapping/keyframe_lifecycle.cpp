#include "extras/vslam_keyframe_localization/keyframe_lifecycle.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <stdexcept>
#include <unordered_set>
#include <vector>

#include "extras/vslam_keyframe_localization/local_mapping_backend.h"

namespace keyframe {
namespace {
double RayAngle(const Vector3& first, const Vector3& second) {
  return std::atan2(first.cross(second).norm(), first.dot(second));
}
}  // namespace
const char* KeyframeLifecycleStatusName(KeyframeLifecycleStatus status) {
  switch (status) {
    case KeyframeLifecycleStatus::kEvaluated:
      return "evaluated";
    case KeyframeLifecycleStatus::kProtected:
      return "protected";
    case KeyframeLifecycleStatus::kInsufficient:
      return "insufficient";
    case KeyframeLifecycleStatus::kNone:
      return "none";
  }
  return "unknown";
}
const char* KeyframeProtectionName(KeyframeProtection protection) {
  switch (protection) {
    case KeyframeProtection::kInitial:
      return "initial";
    case KeyframeProtection::kCurrent:
      return "current";
    case KeyframeProtection::kRecent:
      return "recent";
    case KeyframeProtection::kFixedBoundary:
      return "fixed_boundary";
    case KeyframeProtection::kAnchor:
      return "anchor";
    case KeyframeProtection::kExclusiveObservations:
      return "exclusive_observations";
    case KeyframeProtection::kNoValidBaseline:
      return "no_valid_baseline";
    case KeyframeProtection::kNone:
      return "none";
  }
  return "unknown";
}
KeyframeLifecycleEvaluator::KeyframeLifecycleEvaluator(
    std::filesystem::path output, size_t recent_window, size_t fixed_window,
    size_t observation_cap, size_t observer_cap, size_t keyframe_observer_cap,
    double minimum_baseline_m, bool anchor_archive_only)
    : output_(std::move(output)),
      recent_window_(recent_window),
      fixed_window_(fixed_window),
      observation_cap_(observation_cap),
      observer_cap_(observer_cap),
      keyframe_observer_cap_(keyframe_observer_cap),
      minimum_baseline_m_(minimum_baseline_m),
      anchor_archive_only_(anchor_archive_only) {
  std::filesystem::create_directories(output_);
  csv_.open(output_ / "keyframe_lifecycle.csv");
  if (!csv_) throw std::runtime_error("Cannot write keyframe lifecycle CSV");
  csv_ << "current,candidate,status,protection,map_revision,"
          "geometry_generation,observations,scanned_points,shared_points,"
          "redundant_points,exclusive_points,observer_truncations,"
          "max_baseline_m,baseline_valid,truncated,anchor_references,reason,"
          "max_candidate_angle_rad,max_retained_angle_rad\n";
  csv_ << std::setprecision(17);
}
KeyframeLifecycleEvaluator::~KeyframeLifecycleEvaluator() {
  if (csv_) csv_.flush();
}
std::optional<KeyframeLifecycleEvidence> KeyframeLifecycleEvaluator::Evaluate(
    LocalMappingBackend& backend, int current,
    const std::function<int(int)>& canonicalize) {
  const auto map = backend.Read();
  if (map.keyframes.size() < 2) return std::nullopt;
  while (next_candidate_ < map.keyframes.size()) {
    const size_t index = next_candidate_++;
    const int candidate = map.keyframes[index];
    KeyframeLifecycleEvidence evidence;
    evidence.current = current;
    evidence.candidate = candidate;
    evidence.token = backend.CurrentToken();
    evidence.anchor_references = backend.AnchorReferences(candidate);
    const auto protected_candidate = [&](KeyframeProtection protection) {
      evidence.status = KeyframeLifecycleStatus::kProtected;
      evidence.protection = protection;
      evidence.reason = KeyframeProtectionName(protection);
      Write(evidence);
    };
    if (candidate == map.keyframes.front()) {
      protected_candidate(KeyframeProtection::kInitial);
      continue;
    }
    if (!anchor_archive_only_ && evidence.anchor_references != 0) {
      protected_candidate(KeyframeProtection::kAnchor);
      continue;
    }
    const size_t age = map.keyframes.size() - 1 - index;
    if (candidate == current || age < recent_window_ ||
        age - recent_window_ < fixed_window_) {
      --next_candidate_;
      return std::nullopt;
    }

    const auto& frame = map.frames[candidate];
    const Vector3 candidate_center = frame.pose.Center();
    evidence.observations = frame.observations.size();
    std::unordered_set<int> points;
    for (const auto& observation : frame.observations) {
      if (evidence.scanned_points >= observation_cap_) {
        evidence.truncated = true;
        break;
      }
      ++evidence.scanned_points;
      int point = observation.point;
      if (point < 0 || static_cast<size_t>(point) >= map.points.size())
        continue;
      if (canonicalize) point = canonicalize(point);
      if (point < 0 || static_cast<size_t>(point) >= map.points.size())
        continue;
      if (!map.points[point].position.allFinite()) continue;
      if (!points.insert(point).second) continue;
      const auto observers = backend.BoundedObservers(point, observer_cap_);
      if (!observers) {
        ++evidence.observer_truncations;
        evidence.truncated = true;
        continue;
      }
      if (backend.PointState(point) == LandmarkState::kRetired) continue;
      const auto& position = map.points[point].position;
      const Vector3 candidate_ray = position - candidate_center;
      if (!candidate_ray.allFinite() || candidate_ray.squaredNorm() <= 1e-12) {
        evidence.truncated = true;
        continue;
      }
      std::vector<Vector3> retained_centers;
      double candidate_angle = 0, retained_angle = 0;
      size_t other_keyframes = 0;
      for (int observer : *observers) {
        if (observer == candidate || observer < 0 ||
            static_cast<size_t>(observer) >= map.frames.size() ||
            !map.frames[observer].keyframe ||
            backend.TrackingKeyframeRetired(observer) ||
            backend.LocalBaKeyframeRetired(observer))
          continue;
        ++other_keyframes;
        if (retained_centers.size() >= keyframe_observer_cap_) continue;
        const Vector3 center = map.frames[observer].pose.Center();
        const Vector3 ray = position - center;
        if (!ray.allFinite() || ray.squaredNorm() <= 1e-12) continue;
        const double baseline = (center - candidate_center).norm();
        evidence.max_baseline_m = std::max(evidence.max_baseline_m, baseline);
        if (baseline >= minimum_baseline_m_)
          candidate_angle =
              std::max(candidate_angle, RayAngle(candidate_ray, ray));
        for (const auto& previous : retained_centers)
          if ((center - previous).norm() >= minimum_baseline_m_)
            retained_angle =
                std::max(retained_angle, RayAngle(position - previous, ray));
        retained_centers.push_back(center);
      }
      if (other_keyframes > keyframe_observer_cap_) {
        evidence.truncated = true;
        ++evidence.observer_truncations;
      }
      evidence.max_candidate_angle_rad =
          std::max(evidence.max_candidate_angle_rad, candidate_angle);
      evidence.max_retained_angle_rad =
          std::max(evidence.max_retained_angle_rad, retained_angle);
      const bool point_baseline_valid =
          retained_angle > 1e-6 && retained_angle + 1e-6 >= candidate_angle;
      evidence.baseline_valid |= point_baseline_valid;
      if (other_keyframes == 0) {
        ++evidence.exclusive_points;
      } else {
        ++evidence.shared_points;
        if (point_baseline_valid) ++evidence.redundant_points;
      }
    }
    if (evidence.truncated) {
      evidence.status = KeyframeLifecycleStatus::kInsufficient;
      evidence.reason = evidence.observer_truncations ? "observer_scan_cap"
                        : evidence.scanned_points < frame.observations.size()
                            ? "observation_scan_cap"
                            : "invalid_candidate_ray";
    } else if (evidence.exclusive_points != 0) {
      evidence.status = KeyframeLifecycleStatus::kProtected;
      evidence.protection = KeyframeProtection::kExclusiveObservations;
      evidence.reason = KeyframeProtectionName(evidence.protection);
    } else if (evidence.shared_points > evidence.redundant_points) {
      evidence.status = KeyframeLifecycleStatus::kProtected;
      evidence.protection = KeyframeProtection::kNoValidBaseline;
      evidence.reason = KeyframeProtectionName(evidence.protection);
    } else if (evidence.redundant_points != 0) {
      evidence.status = KeyframeLifecycleStatus::kEvaluated;
    } else {
      evidence.status = KeyframeLifecycleStatus::kInsufficient;
      evidence.reason = "no_supported_points";
    }
    Write(evidence);
    return evidence;
  }
  return std::nullopt;
}
void KeyframeLifecycleEvaluator::Write(const KeyframeLifecycleEvidence& e) {
  if (!csv_) throw std::runtime_error("Keyframe lifecycle CSV is closed");
  ++statistics_.rows;
  if (e.status == KeyframeLifecycleStatus::kEvaluated)
    ++statistics_.evaluated;
  else if (e.status == KeyframeLifecycleStatus::kProtected)
    ++statistics_.protected_candidates;
  else if (e.status == KeyframeLifecycleStatus::kInsufficient)
    ++statistics_.insufficient;
  csv_ << e.current << ',' << e.candidate << ','
       << KeyframeLifecycleStatusName(e.status) << ','
       << KeyframeProtectionName(e.protection) << ',' << e.token.revision << ','
       << e.token.geometry_generation << ',' << e.observations << ','
       << e.scanned_points << ',' << e.shared_points << ','
       << e.redundant_points << ',' << e.exclusive_points << ','
       << e.observer_truncations << ',' << e.max_baseline_m << ','
       << (e.baseline_valid ? 1 : 0) << ',' << (e.truncated ? 1 : 0) << ','
       << e.anchor_references << ',' << e.reason << ','
       << e.max_candidate_angle_rad << ',' << e.max_retained_angle_rad << '\n';
  csv_.flush();
  if (!csv_) throw std::runtime_error("Cannot write keyframe lifecycle CSV");
}
}  // namespace keyframe
