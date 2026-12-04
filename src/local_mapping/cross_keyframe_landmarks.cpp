#include "extras/vslam_keyframe_localization/cross_keyframe_landmarks.h"

#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>
#include <unordered_set>

#include "extras/vslam_keyframe_localization/keyframe_neighborhood.h"
#include "extras/vslam_keyframe_localization/stereo_factor_factory.h"

namespace keyframe {
namespace {
constexpr size_t kCachedKeyframes = 6;
constexpr int kCorners = 96;
constexpr size_t kAttemptLimit = 192;
constexpr size_t kPointLimit = 24;
constexpr size_t kNeighborhoodScans = 4096;
constexpr double kMinRange = .3, kMaxRange = 65;
constexpr double kMinAngle = .01745329252;
constexpr double kReprojectionPixels = 2;
constexpr double kMaxRelativeSigma = .25;

Eigen::Vector2d PixelVector(cv::Point2f pixel) { return {pixel.x, pixel.y}; }

bool InImage(const Eigen::Vector2d& pixel, const CameraModel& model) {
  const auto& calibration = model.calibration();
  return pixel.allFinite() && pixel.x() >= 0 && pixel.y() >= 0 &&
         pixel.x() < calibration.width && pixel.y() < calibration.height;
}

bool Reprojection(const StereoCameraRig& rig, const Eigen::Matrix2d& whitening,
                  const CameraPose& pose, const Vector3& world,
                  const Eigen::Vector2d& measured, double threshold,
                  Eigen::Matrix<double, 2, 3>& jacobian) {
  const Vector3 local = pose.Transform(world);
  Eigen::Vector2d projected;
  if (!rig.ProjectLeft(local, projected) || !InImage(projected, rig.left()))
    return false;
  const auto residual = projected - measured;
  if (residual.norm() > kReprojectionPixels ||
      (whitening * residual).squaredNorm() > threshold)
    return false;
  const double step = std::max(1., local.norm()) * 1e-6;
  for (int j = 0; j < 3; ++j) {
    const Vector3 offset = pose.rotation.col(j) * step;
    Eigen::Vector2d plus, minus;
    if (!rig.ProjectLeft(local + offset, plus) ||
        !rig.ProjectLeft(local - offset, minus))
      return false;
    jacobian.col(j) = whitening * (plus - minus) / (2 * step);
  }
  return jacobian.allFinite();
}

cv::Mat FeatureMask(const cv::Mat& gray, const StereoFrame& frame, int radius) {
  cv::Mat mask(gray.size(), CV_8U, cv::Scalar(255));
  for (const auto& o : frame.observations) {
    if (std::isfinite(o.pixel.x) && std::isfinite(o.pixel.y) &&
        o.pixel.x >= 0 && o.pixel.y >= 0 && o.pixel.x < gray.cols &&
        o.pixel.y < gray.rows)
      cv::circle(mask, o.pixel, radius, cv::Scalar(0), cv::FILLED);
  }
  return mask;
}

bool CanUse(const cv::Mat& mask, cv::Point2f pixel) {
  constexpr int kBorder = 12;
  return std::isfinite(pixel.x) && std::isfinite(pixel.y) &&
         pixel.x >= kBorder && pixel.y >= kBorder &&
         pixel.x < mask.cols - kBorder && pixel.y < mask.rows - kBorder &&
         mask.at<unsigned char>(cvRound(pixel.y), cvRound(pixel.x));
}

bool ValidImage(const cv::Mat& gray) {
  return gray.type() == CV_8UC1 && gray.rows >= 32 && gray.cols >= 32;
}
}  // namespace

std::optional<CrossKeyframeGeometry> TriangulateCrossKeyframe(
    const StereoFactorFactory& factory, const CameraPose& host,
    const CameraPose& current, cv::Point2f host_pixel,
    cv::Point2f current_pixel) {
  if (!factory.geometry() || !factory.noise()) return {};
  const auto& rig = factory.geometry()->workingModel()->rig();
  const auto a = PixelVector(host_pixel), b = PixelVector(current_pixel);
  if (!InImage(a, rig.left()) || !InImage(b, rig.left())) return {};
  Vector3 f0, f1;
  if (!rig.UnprojectLeft(a, f0) || !rig.UnprojectLeft(b, f1)) return {};
  const Vector3 world0 = host.rotation.transpose() * f0;
  const Vector3 world1 = current.rotation.transpose() * f1;
  const Vector3 center0 = host.Center(), center1 = current.Center();
  const double dot = world0.dot(world1);
  if (!(std::abs(dot) < std::cos(kMinAngle))) return {};
  const double determinant = 1 - dot * dot;
  const Vector3 baseline = center1 - center0;
  const double a_baseline = world0.dot(baseline);
  const double b_baseline = world1.dot(baseline);
  const double a_range = (a_baseline - dot * b_baseline) / determinant;
  const double b_range = (dot * a_baseline - b_baseline) / determinant;
  if (!(a_range >= kMinRange && a_range <= kMaxRange && b_range >= kMinRange &&
        b_range <= kMaxRange))
    return {};
  const Vector3 world =
      .5 * (center0 + a_range * world0 + center1 + b_range * world1);
  if (!world.allFinite()) return {};

  Eigen::Matrix<double, 2, 3> jacobian0, jacobian1;
  const auto whitening = factory.noise()->Whitening(false);
  const double gate = factory.noise()->ChiSquareThreshold(2);
  if (!Reprojection(rig, whitening, host, world, a, gate, jacobian0) ||
      !Reprojection(rig, whitening, current, world, b, gate, jacobian1))
    return {};
  const Matrix3 info =
      jacobian0.transpose() * jacobian0 + jacobian1.transpose() * jacobian1;
  const Eigen::LDLT<Matrix3> factor(info);
  if (factor.info() != Eigen::Success || !factor.isPositive()) return {};
  const double var0 = world0.dot(factor.solve(world0));
  const double var1 = world1.dot(factor.solve(world1));
  if (!(var0 > 0) || !(var1 > 0)) return {};
  const double sigma =
      std::max(std::sqrt(var0) / a_range, std::sqrt(var1) / b_range);
  if (!(sigma <= kMaxRelativeSigma)) return {};
  return CrossKeyframeGeometry{world, sigma, std::acos(dot)};
}

void CrossKeyframeTracker::Remember(const cv::Mat& gray,
                                    const StereoFrame& committed) {
  if (!committed.keyframe || !ValidImage(gray)) return;
  if (!cache_.empty() && committed.id <= cache_.back().id) return;
  auto mask = FeatureMask(gray, committed, 5);
  std::vector<cv::Point2f> corners;
  cv::goodFeaturesToTrack(gray, corners, kCorners, .015, 7, mask);
  corners.erase(
      std::remove_if(corners.begin(), corners.end(),
                     [&](auto pixel) { return !CanUse(mask, pixel); }),
      corners.end());
  if (cache_.size() == kCachedKeyframes) cache_.pop_front();
  cache_.push_back({committed.id, gray.clone(), std::move(corners)});
}

const CrossKeyframeTracker::CachedKeyframe& CrossKeyframeTracker::Cached(
    int id) const {
  return *std::find_if(cache_.begin(), cache_.end(),
                       [id](const auto& cached) { return cached.id == id; });
}

std::vector<int> CrossKeyframeTracker::RankHosts(
    const cv::Mat& current_gray, const StereoFrame& current,
    const std::vector<StereoFrame>& frames, const std::vector<Landmark>& points,
    CrossKeyframeStatistics& statistics) const {
  std::vector<const StereoFrame*> eligible;
  for (const auto& entry : cache_) {
    if (entry.id < 0 || static_cast<size_t>(entry.id) >= frames.size() ||
        entry.gray.size() != current_gray.size())
      continue;
    const auto& host = frames[entry.id];
    if (host.id != entry.id || !host.keyframe || host.id >= current.id ||
        host.timestamp >= current.timestamp ||
        current.timestamp - host.timestamp > kCrossKeyframeMaxHostAgeNs)
      continue;
    eligible.push_back(&host);
  }
  statistics.candidate_hosts = eligible.size();
  if (eligible.empty()) return {};
  std::unordered_set<int> observed;
  for (const auto& o : current.observations)
    if (o.point >= 0 && static_cast<size_t>(o.point) < points.size())
      observed.insert(o.point);
  const auto center = current.pose.Center();
  const auto ranked = RankKeyframeNeighborhood(
      eligible, kNeighborhoodScans, LocalBaNeighborhood::kCovisibility,
      [&](int id) -> std::optional<NeighborhoodReference> {
        if (!observed.count(id)) return {};
        return NeighborhoodReference{id, points[id].position, center};
      },
      false);
  statistics.neighborhood_scans = ranked.scanned_observations;
  statistics.budget_exhausted = ranked.scan_truncated;

  return ranked.ranked_ids;
}

std::vector<CrossKeyframeMatch> CrossKeyframeTracker::Propose(
    const cv::Mat& current_gray, const StereoFrame& current,
    const std::vector<StereoFrame>& frames, const std::vector<Landmark>& points,
    const StereoFactorFactory& factory) {
  statistics_ = {};
  if (!ValidImage(current_gray)) return {};
  const auto ranked =
      RankHosts(current_gray, current, frames, points, statistics_);
  if (ranked.empty()) return {};

  auto available = FeatureMask(current_gray, current, 5);
  std::vector<CrossKeyframeMatch> result;
  const cv::TermCriteria criteria(
      cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 25, .01);
  for (int id : ranked) {
    if (statistics_.attempted >= kAttemptLimit ||
        result.size() >= kPointLimit) {
      statistics_.budget_exhausted = true;
      break;
    }
    ++statistics_.host_cursor;
    const auto& entry = Cached(id);
    auto host_mask = FeatureMask(entry.gray, frames[id], 5);
    std::vector<cv::Point2f> before;
    for (const auto pixel : entry.corners) {
      if (statistics_.attempted + before.size() >= kAttemptLimit) {
        statistics_.budget_exhausted = true;
        break;
      }
      if (CanUse(host_mask, pixel)) before.push_back(pixel);
    }
    if (before.empty()) continue;
    statistics_.attempted += before.size();
    std::vector<cv::Point2f> after, reverse;
    std::vector<unsigned char> found, returned;
    std::vector<float> error, ignored_error;
    cv::calcOpticalFlowPyrLK(entry.gray, current_gray, before, after, found,
                             error, {21, 21}, 3, criteria);
    cv::calcOpticalFlowPyrLK(current_gray, entry.gray, after, reverse, returned,
                             ignored_error, {21, 21}, 3, criteria);
    for (size_t i = 0; i < after.size(); ++i) {
      if (result.size() == kPointLimit) {
        statistics_.budget_exhausted = true;
        break;
      }
      if (!found[i] || !returned[i] || !(error[i] <= 25) ||
          !CanUse(available, after[i]) ||
          !(cv::norm(reverse[i] - before[i]) <= .65))
        continue;
      ++statistics_.matched;
      if (!TriangulateCrossKeyframe(factory, frames[id].pose, current.pose,
                                    before[i], after[i]))
        continue;
      result.push_back({id, before[i], after[i]});
      cv::circle(available, after[i], 5, cv::Scalar(0), cv::FILLED);
      ++statistics_.triangulated;
    }
  }
  return result;
}
std::vector<CrossKeyframeLink> CrossKeyframeTracker::ProposeLinks(
    const cv::Mat& current_gray, const StereoFrame& current,
    const std::vector<StereoFrame>& frames, const std::vector<Landmark>& points,
    const StereoFactorFactory& factory) {
  auto& stats = link_statistics_;
  stats = {};
  if (!ValidImage(current_gray) || !factory.geometry() || !factory.noise())
    return {};
  const auto ranked = RankHosts(current_gray, current, frames, points, stats);
  if (ranked.empty()) return {};
  const auto& rig = factory.geometry()->workingModel()->rig();
  const auto whitening = factory.noise()->Whitening(false);
  const double gate = factory.noise()->ChiSquareThreshold(2);
  const auto compatible = [&](const Eigen::Vector2d& error) {
    return error.norm() <= kReprojectionPixels &&
           (whitening * error).squaredNorm() <= gate;
  };

  auto available = FeatureMask(current_gray, current, 5);
  cv::Mat host_bounds(current_gray.size(), CV_8UC1, cv::Scalar(255));
  std::unordered_set<int> used;
  for (const auto& observation : current.observations)
    used.insert(observation.point);

  std::vector<CrossKeyframeLink> result;
  const cv::TermCriteria criteria(
      cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 25, .01);
  for (int id : ranked) {
    if (stats.attempted >= kAttemptLimit || result.size() >= kPointLimit ||
        stats.point_scans >= kNeighborhoodScans) {
      stats.budget_exhausted = true;
      break;
    }
    ++stats.host_cursor;
    const auto& entry = Cached(id);
    const auto& host = frames[id];
    std::vector<cv::Point2f> before, after;
    std::vector<int> ids;
    std::unordered_set<int> considered;
    for (const auto& observation : host.observations) {
      if (stats.attempted + before.size() >= kAttemptLimit ||
          stats.point_scans >= kNeighborhoodScans) {
        stats.budget_exhausted = true;
        break;
      }
      ++stats.point_scans;
      const int point = observation.point;
      if (point < 0 || static_cast<size_t>(point) >= points.size() ||
          used.count(point) || !CanUse(host_bounds, observation.pixel) ||
          considered.count(point))
        continue;
      const auto& xyz = points[point].position;
      Eigen::Vector2d host_pixel, next_pixel;
      if (!rig.ProjectLeft(host.pose.Transform(xyz), host_pixel) ||
          !compatible(host_pixel - PixelVector(observation.pixel)) ||
          !rig.ProjectLeft(current.pose.Transform(xyz), next_pixel) ||
          !InImage(next_pixel, rig.left()))
        continue;
      const cv::Point2f estimate(float(next_pixel.x()), float(next_pixel.y()));
      if (!CanUse(available, estimate)) continue;
      considered.insert(point);
      before.push_back(observation.pixel);
      after.push_back(estimate);
      ids.push_back(point);
    }
    if (before.empty()) continue;
    stats.attempted += before.size();
    const auto projected = after;
    std::vector<cv::Point2f> reverse = before;
    std::vector<unsigned char> found, returned;
    std::vector<float> error, ignored_error;
    cv::calcOpticalFlowPyrLK(entry.gray, current_gray, before, after, found,
                             error, {21, 21}, 3, criteria,
                             cv::OPTFLOW_USE_INITIAL_FLOW);
    cv::calcOpticalFlowPyrLK(current_gray, entry.gray, after, reverse, returned,
                             ignored_error, {21, 21}, 3, criteria,
                             cv::OPTFLOW_USE_INITIAL_FLOW);
    for (size_t i = 0; i < after.size(); ++i) {
      if (result.size() >= kPointLimit) {
        stats.budget_exhausted = true;
        break;
      }
      if (!found[i] || !returned[i] || !(error[i] <= 25) ||
          !CanUse(available, after[i]) ||
          !(cv::norm(reverse[i] - before[i]) <= .65) ||
          !compatible(PixelVector(after[i] - projected[i])))
        continue;
      used.insert(ids[i]);
      result.push_back({id, ids[i], after[i]});
      cv::circle(available, after[i], 5, cv::Scalar(0), cv::FILLED);
      ++stats.matched;
    }
  }
  return result;
}

}  // namespace keyframe
