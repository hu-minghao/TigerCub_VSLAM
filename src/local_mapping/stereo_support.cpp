#include "extras/vslam_keyframe_localization/stereo_support.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace keyframe {
namespace {
struct DepthCounts {
  size_t near = 0;
  size_t far = 0;
  size_t mono = 0;
  size_t invalid_stereo = 0;
};

std::optional<double> MeasurementDepth(const Observation& observation,
                                       const Camera& camera) {
  if (observation.right < 0) return std::nullopt;
  const double left = observation.pixel.x;
  const double right = observation.right;
  const double disparity = left - right;
  if (!std::isfinite(left) || !std::isfinite(right) ||
      !std::isfinite(disparity) || disparity <= 0)
    return std::nullopt;
  const double depth = camera.fx * camera.baseline / disparity;
  if (!std::isfinite(depth) || depth <= 0) return std::nullopt;
  return depth;
}

void CountObservation(const Observation& observation, const Camera& camera,
                      double near_depth, DepthCounts& counts,
                      std::vector<double>& disparities) {
  if (observation.right < 0) {
    ++counts.mono;
    return;
  }
  const auto depth = MeasurementDepth(observation, camera);
  if (!depth) {
    ++counts.invalid_stereo;
    return;
  }
  const double disparity = observation.pixel.x - observation.right;
  disparities.push_back(disparity);
  if (*depth < near_depth)
    ++counts.near;
  else
    ++counts.far;
}

std::optional<double> MapDepth(const StereoFrame& frame,
                               const Observation& observation,
                               const std::vector<Landmark>& points) {
  if (observation.point < 0 ||
      static_cast<size_t>(observation.point) >= points.size())
    return std::nullopt;
  const Vector3 camera_point = frame.pose.Transform(
      points[static_cast<size_t>(observation.point)].position);
  const double depth = camera_point.z();
  if (!std::isfinite(depth) || depth <= 0) return std::nullopt;
  return depth;
}

std::optional<double> RawReprojectionRmse(const StereoFrame& frame,
                                          const std::vector<Landmark>& points,
                                          const Camera& camera,
                                          size_t prefix_count) {
  double squared_error = 0;
  size_t scalar_count = 0;
  for (size_t index = 0; index < prefix_count; ++index) {
    const Observation& observation = frame.observations[index];
    if (observation.point < 0 ||
        static_cast<size_t>(observation.point) >= points.size())
      continue;
    const Vector3 camera_point = frame.pose.Transform(
        points[static_cast<size_t>(observation.point)].position);
    const double z = camera_point.z();
    if (!camera_point.allFinite() || z <= 0 ||
        !std::isfinite(observation.pixel.x) ||
        !std::isfinite(observation.pixel.y))
      continue;
    const double u = camera.fx * camera_point.x() / z + camera.cx;
    const double v = camera.fy * camera_point.y() / z + camera.cy;
    if (!std::isfinite(u) || !std::isfinite(v)) continue;
    const double du = observation.pixel.x - u;
    const double dv = observation.pixel.y - v;
    squared_error += du * du + dv * dv;
    scalar_count += 2;

    const auto measurement_depth = MeasurementDepth(observation, camera);
    if (measurement_depth) {
      const double predicted_right = u - camera.fx * camera.baseline / z;
      const double right_error = observation.right - predicted_right;
      if (std::isfinite(predicted_right) && std::isfinite(right_error)) {
        squared_error += right_error * right_error;
        ++scalar_count;
      }
    }
  }
  if (scalar_count == 0) return std::nullopt;
  return std::sqrt(squared_error / static_cast<double>(scalar_count));
}

double Quantile(const std::vector<double>& sorted, double q) {
  const size_t index = static_cast<size_t>(
      std::floor(q * static_cast<double>(sorted.size() - 1)));
  return sorted[index];
}

void WriteOptional(std::ostream& output, const std::optional<double>& value) {
  if (value) output << *value;
}
}  // namespace

StereoSupportLog::StereoSupportLog(const Camera& camera,
                                   const std::filesystem::path& csv_path)
    : camera_(camera), near_depth_(35 * camera.baseline), output_(csv_path) {
  if (!std::isfinite(camera_.fx) || camera_.fx <= 0 ||
      !std::isfinite(camera_.baseline) || camera_.baseline <= 0 ||
      !std::isfinite(near_depth_))
    throw std::invalid_argument(
        "Invalid stereo camera for support diagnostics");
  if (!output_)
    throw std::runtime_error("Cannot open stereo support CSV: " +
                             csv_path.string());
  output_ << "frame_id,timestamp_ns,keyframe,due_initial,due_gap,"
             "due_low_count,frames_since_keyframe,pre_add_count,"
             "pre_add_stereo_near,pre_add_stereo_far,pre_add_mono,"
             "pre_add_invalid_stereo,pre_add_map_near,pre_add_disparity_p10,"
             "pre_add_disparity_p50,pre_add_disparity_p90,"
             "pre_add_raw_reprojection_rmse_px,added_count,added_stereo_near,"
             "added_stereo_far,near_depth_m,due_near\n";
  output_.flush();
  if (!output_)
    throw std::runtime_error("Cannot write stereo support CSV header: " +
                             csv_path.string());
}

void StereoSupportLog::Record(const StereoFrame& frame,
                              const std::vector<Landmark>& points,
                              size_t pre_add_count, int frames_since_keyframe,
                              bool due_gap, bool due_low_count, bool due_near) {
  if (pre_add_count > frame.observations.size())
    throw std::invalid_argument(
        "Stereo support prefix exceeds observation count");

  DepthCounts prefix_counts;
  size_t map_near = 0;
  std::vector<double> disparities;
  disparities.reserve(pre_add_count);
  for (size_t index = 0; index < pre_add_count; ++index) {
    const Observation& observation = frame.observations[index];
    CountObservation(observation, camera_, near_depth_, prefix_counts,
                     disparities);
    const auto map_depth = MapDepth(frame, observation, points);
    if (map_depth && *map_depth < near_depth_) ++map_near;
  }
  std::sort(disparities.begin(), disparities.end());
  const std::optional<double> p10 =
      disparities.empty() ? std::nullopt
                          : std::optional<double>(Quantile(disparities, .1));
  const std::optional<double> p50 =
      disparities.empty() ? std::nullopt
                          : std::optional<double>(Quantile(disparities, .5));
  const std::optional<double> p90 =
      disparities.empty() ? std::nullopt
                          : std::optional<double>(Quantile(disparities, .9));
  const auto reprojection =
      RawReprojectionRmse(frame, points, camera_, pre_add_count);

  DepthCounts added_counts;
  for (size_t index = pre_add_count; index < frame.observations.size(); ++index)
    CountObservation(frame.observations[index], camera_, near_depth_,
                     added_counts, disparities);

  output_ << std::setprecision(17) << frame.id << ',' << frame.timestamp << ','
          << (frame.keyframe ? 1 : 0) << ',' << (frame.id == 0 ? 1 : 0) << ','
          << (frame.id > 0 && due_gap ? 1 : 0) << ','
          << (frame.id > 0 && due_low_count ? 1 : 0) << ','
          << frames_since_keyframe << ',' << pre_add_count << ','
          << prefix_counts.near << ',' << prefix_counts.far << ','
          << prefix_counts.mono << ',' << prefix_counts.invalid_stereo << ','
          << map_near << ',';
  WriteOptional(output_, p10);
  output_ << ',';
  WriteOptional(output_, p50);
  output_ << ',';
  WriteOptional(output_, p90);
  output_ << ',';
  WriteOptional(output_, reprojection);
  output_ << ',' << frame.observations.size() - pre_add_count << ','
          << added_counts.near << ',' << added_counts.far << ',' << near_depth_
          << ',' << (frame.id > 0 && due_near ? 1 : 0) << '\n';
  output_.flush();
  if (!output_) throw std::runtime_error("Cannot write stereo support CSV row");
}
}  // namespace keyframe
