#include <algorithm>
#include <limits>
#include <map>
#include <utility>

#include "extras/vslam_keyframe_localization/aliases.h"
#include "extras/vslam_keyframe_localization/cross_keyframe_landmarks.h"
#include "extras/vslam_keyframe_localization/local_mapping_backend.h"

namespace keyframe {
namespace {
constexpr size_t kMaxBatch = 32;
bool RecentHost(const std::vector<StereoFrame>& frames,
                const StereoFrame& current, int host) {
  return host >= 0 && host < current.id && frames[host].keyframe &&
         current.timestamp - frames[host].timestamp <=
             kCrossKeyframeMaxHostAgeNs;
}
bool Visible(const StereoCameraRig& rig, const CameraPose& pose,
             const Landmark& point, cv::Point2f pixel) {
  const Eigen::Vector2d measured(pixel.x, pixel.y);
  const auto& calibration = rig.left().calibration();
  if (!measured.allFinite() || measured.x() < 0 || measured.y() < 0 ||
      measured.x() >= calibration.width || measured.y() >= calibration.height)
    return false;
  const auto local = pose.Transform(point.position);
  const double range = local.norm();
  if (!(range >= .3 && range <= 65)) return false;
  Vector3 ray;
  Eigen::Vector2d projected;
  return rig.UnprojectLeft(measured, ray) && ray.dot(local) > 0 &&
         rig.ProjectLeft(local, projected) && projected.x() >= 0 &&
         projected.y() >= 0 && projected.x() < calibration.width &&
         projected.y() < calibration.height &&
         (projected - measured).squaredNorm() <= 4;
}
bool Unoccupied(const StereoFrame& frame, cv::Point2f pixel) {
  return std::none_of(frame.observations.begin(), frame.observations.end(),
                      [&](const Observation& observation) {
                        const auto delta = observation.pixel - pixel;
                        return delta.dot(delta) <= 9;
                      });
}
}  // namespace

void LocalMappingBackend::CheckCrossKeyframeSource(
    const LocalMapToken& source) const {
  CheckAvailable();
  if (pending_ || frames_.empty() || !frames_.back().keyframe ||
      source.reference_frame != token_.reference_frame ||
      source.reference_timestamp != token_.reference_timestamp ||
      source.revision != token_.revision ||
      !AcceptMapFeedback(
          {source, source.reference_frame, source.reference_timestamp}, token_,
          {frames_, points_, keyframes_}, nullptr))
    throw std::invalid_argument(
        "Cross-keyframe write requires current keyframe");
}

size_t LocalMappingBackend::CommitCrossKeyframeLandmarks(
    const LocalMapToken& source,
    const std::vector<CrossKeyframeMatch>& matches) {
  CheckCrossKeyframeSource(source);
  if (matches.empty()) return 0;
  const size_t limit = std::min(matches.size(), kMaxBatch);
  if (points_.size() >
      static_cast<size_t>(std::numeric_limits<int>::max()) - limit)
    throw std::overflow_error("Too many cross-keyframe landmark slots");
  auto current = frames_.back();
  std::map<int, StereoFrame> hosts;
  std::vector<Landmark> points;
  LandmarkManager::Prepared origins;
  struct HostBirth {
    int host;
    size_t ordinal;
    double sigma, parallax;
  };
  std::vector<HostBirth> host_births;
  for (size_t i = 0; i < limit; ++i) {
    if (current.observations.size() >= max_observations_) break;
    const auto& match = matches[i];
    if (!RecentHost(frames_, current, match.host) ||
        !Unoccupied(current, match.current_pixel))
      continue;
    const auto entry = hosts.find(match.host);
    const auto& host =
        entry == hosts.end() ? frames_[match.host] : entry->second;
    if (host.observations.size() >= max_observations_ ||
        !Unoccupied(host, match.host_pixel))
      continue;
    const auto geometry =
        TriangulateCrossKeyframe(*factory_, host.pose, current.pose,
                                 match.host_pixel, match.current_pixel);
    if (!geometry) continue;
    const auto id = static_cast<int>(points_.size() + points.size());
    auto& staged_host = hosts.try_emplace(match.host, host).first->second;
    host_births.push_back({match.host, staged_host.observations.size(),
                           geometry->relative_sigma,
                           geometry->parallax_radians});
    staged_host.observations.push_back({id, match.host_pixel, -1, -1});
    current.observations.push_back({id, match.current_pixel, -1, -1});
    points.push_back({geometry->world});
    const auto local = current.pose.Transform(geometry->world);
    LandmarkOrigin origin;
    origin.source = LandmarkSource::kCrossKeyframe;
    origin.birth_keyframe = current.id;
    origin.point_left = {local.x(), local.y(), local.z()};
    origins.push_back(std::move(origin));
  }
  if (points.empty()) return 0;

  std::vector<FrozenObservationFrame> records;
  size_t observations = current.observations.size();
  const size_t offset = observations - points.size();
  // Stamp hosts first so the current view can reuse the same track identity,
  // while the publisher still assigns separate groups and measurement IDs.
  for (auto& [id, host] : hosts) {
    Stamp(host);
    ValidateFrame(host, points_.size() + points.size());
    observations += host.observations.size();
    records.push_back(FreezeObservations(host));
  }
  for (size_t i = 0; i < origins.size(); ++i) {
    auto& origin = origins[i];
    const auto& [host, ordinal, sigma, parallax] = host_births[i];
    const auto& observation = hosts.at(host).observations[ordinal];
    origin.cross_keyframe = std::make_shared<const CrossKeyframeBirth>(
        CrossKeyframeBirth{host, observation, sigma, parallax});
    current.observations[offset + i].binding = observation.binding;
  }
  Stamp(current);
  ValidateFrame(current, points_.size() + points.size());
  for (size_t i = 0; i < origins.size(); ++i)
    origins[i].measurement = current.observations[offset + i];
  records.push_back(FreezeObservations(current));
  PreparedObservationWrite prepared(observations_, std::move(records));

  // Reserve all storage before any formal write. Geometry generation changes
  // after the bound observations, point slots and origins are all installed.
  const size_t needed = points_.size() + points.size();
  if (needed > points_.capacity()) {
    const size_t capacity = points_.capacity();
    const size_t grown =
        capacity <= points_.max_size() / 2 ? capacity * 2 : points_.max_size();
    points_.reserve(std::max(needed, grown));
  }
  landmarks_.ReserveAppend(points.size());
  prepared.Commit();
  for (auto& [id, host] : hosts)
    frames_[id].observations.swap(host.observations);
  frames_.back().observations.swap(current.observations);
  points_.insert(points_.end(), points.begin(), points.end());
  landmarks_.InstallAppend(std::move(origins));
  RecordObservationUpdate(hosts.size() + 1, observations);
  Advance(true);
  return points.size();
}
size_t LocalMappingBackend::CommitCrossKeyframeLinks(
    const LocalMapToken& source, const std::vector<CrossKeyframeLink>& links) {
  CheckCrossKeyframeSource(source);
  if (links.empty() || frames_.back().observations.size() >= max_observations_)
    return 0;
  auto current = frames_.back();
  std::array<double, 2> exposure{};
  if (!current.observations.empty())
    exposure = current.observations.front().binding->exposure_seconds;
  const auto canonical = [&](int id) {
    return local_landmark_aliases_ ? local_landmark_aliases_->Canonical(id)
                                   : id;
  };
  const auto& rig = factory_->geometry()->workingModel()->rig();
  for (size_t i = 0; i < std::min(links.size(), kMaxBatch); ++i) {
    if (current.observations.size() >= max_observations_) break;
    const auto& link = links[i];
    if (!RecentHost(frames_, current, link.host) || link.point < 0 ||
        static_cast<size_t>(link.point) >= points_.size())
      continue;
    const int id = canonical(link.point);
    if (landmarks_.retired_[id] ||
        std::any_of(current.observations.begin(), current.observations.end(),
                    [&](const auto& o) { return canonical(o.point) == id; }) ||
        !Unoccupied(current, link.current_pixel))
      continue;
    const auto& host = frames_[link.host];
    const auto& point = points_[id];
    if (!Visible(rig, current.pose, point, link.current_pixel)) continue;
    const auto match =
        std::find_if(host.observations.begin(), host.observations.end(),
                     [&](const Observation& o) {
                       return canonical(o.point) == id &&
                              Visible(rig, host.pose, point, o.pixel) &&
                              factory_->Inlier(host.pose, o, point, 3.5);
                     });
    if (match == host.observations.end()) continue;

    // Bind the actual current measurement independently of the host while
    // preserving the track identity for cross-frame diagnostics.
    StereoFrame measurement;
    measurement.id = current.id;
    measurement.timestamp = current.timestamp;
    measurement.observations.push_back(
        {id, link.current_pixel, -1, -1, 1, match->binding});
    Stamp(measurement, exposure);
    auto& candidate = measurement.observations.front();
    if (factory_->Inlier(current.pose, candidate, point, 3.5))
      current.observations.push_back(std::move(candidate));
  }
  const size_t added =
      current.observations.size() - frames_.back().observations.size();
  if (!added) return 0;
  ValidateFrame(current, points_.size());
  std::vector<FrozenObservationFrame> records;
  records.push_back(FreezeObservations(current));
  PreparedObservationWrite prepared(observations_, std::move(records));
  prepared.Commit();
  const size_t count = current.observations.size();
  frames_.back().observations.swap(current.observations);
  RecordObservationUpdate(1, count);
  Advance(true);
  return added;
}
}  // namespace keyframe
