#include "01_parallax_observation_characteristics/01_scene.h"

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <random>
#include <stdexcept>

namespace parallax_observation {
cv::Scalar point_color(double depth) {
  const double t = std::max(0.0, std::min(1.0, (depth - 4.0) / 5.0));
  return {230 - 170 * t, 100, 50 + 200 * t};  // BGR: near blue, far red.
}
Frame render_frame(int camera_id, const Camera& camera,
                   const std::vector<Vec3>& points, const Intrinsics& k) {
  Frame f;
  f.image = cv::Mat(k.height, k.width, CV_8UC3, cv::Scalar(29, 24, 19));
  for (size_t j = 0; j < points.size(); ++j) {
    double u, v, depth;
    if (!project(points[j], camera, k, u, v, depth)) continue;
    f.features.push_back({camera_id, static_cast<int>(j), u, v, depth});
    cv::circle(f.image, {cvRound(u), cvRound(v)}, 3, point_color(depth),
               cv::FILLED, cv::LINE_AA);
  }
  f.marked = f.image.clone();
  for (const auto& o : f.features)
    cv::circle(f.marked, {cvRound(o.u), cvRound(o.v)}, 6,
               cv::Scalar(0, 220, 255), 1, cv::LINE_AA);
  cv::putText(f.marked,
              "Camera " + std::to_string(camera_id) + " | " +
                  std::to_string(f.features.size()) + "/" +
                  std::to_string(points.size()),
              {12, 28}, cv::FONT_HERSHEY_SIMPLEX, 0.65,
              cv::Scalar(255, 255, 255), 2, cv::LINE_AA);
  cv::cvtColor(f.marked, f.rgb, cv::COLOR_BGR2RGB);
  return f;
}
std::vector<CommonFeature> find_common(const std::vector<Vec3>& points,
                                       const std::vector<Camera>& cameras,
                                       const std::vector<Frame>& frames,
                                       int source) {
  std::vector<CommonFeature> common;
  if (source < 0 || source >= 5 || cameras.size() < 6 || frames.size() < 6)
    return common;
  std::vector<const Observation*> reference(points.size(), nullptr);
  for (const auto& o : frames[source].features) reference[o.point] = &o;
  for (const auto& o : frames[5].features) {
    const Observation* first = reference[o.point];
    if (!first) continue;
    const Vec3 ray_a = (points[o.point] - cameras[source].center).normalized();
    const Vec3 ray_b = (points[o.point] - cameras[5].center).normalized();
    const double dot = std::max(-1.0, std::min(1.0, ray_a.dot(ray_b)));
    common.push_back({o.point, *first, o, std::acos(dot) * 180.0 / kPi});
  }
  return common;
}
void write_landmarks(const fs::path& output, const std::vector<Vec3>& points) {
  std::ofstream out(output / "landmarks.csv");
  if (!out) throw std::runtime_error("Cannot write landmarks.csv");
  out << "point_id,x,y,z\n" << std::fixed << std::setprecision(6);
  for (size_t i = 0; i < points.size(); ++i)
    out << i << ',' << points[i].x() << ',' << points[i].y() << ','
        << points[i].z() << '\n';
}
void write_camera(const fs::path& output, const Frame& f, int camera_id) {
  const fs::path dir = output / "images";
  fs::create_directories(dir);
  const std::string stem = "camera_" + std::to_string(camera_id);
  if (!cv::imwrite((dir / (stem + ".png")).string(), f.image) ||
      !cv::imwrite((dir / (stem + "_features.png")).string(), f.marked))
    throw std::runtime_error("Cannot save PNG for " + stem);
  std::ofstream out(dir / (stem + "_features.txt"));
  if (!out) throw std::runtime_error("Cannot write feature TXT for " + stem);
  out << "# point_id u v depth\n" << std::fixed << std::setprecision(6);
  for (const auto& o : f.features)
    out << o.point << ' ' << o.u << ' ' << o.v << ' ' << o.depth << '\n';
}
void write_pose_and_observations(const fs::path& output,
                                 const std::vector<Camera>& cameras,
                                 const std::vector<Frame>& frames) {
  std::ofstream poses(output / "cameras.csv");
  std::ofstream observations(output / "observations.txt");
  if (!poses || !observations)
    throw std::runtime_error("Cannot write pose or observation table");
  poses << "camera_id,tx,ty,tz,qx,qy,qz,qw\n"
        << std::fixed << std::setprecision(6);
  observations << "# camera_id point_id u v depth\n"
               << std::fixed << std::setprecision(6);
  for (size_t i = 0; i < cameras.size(); ++i) {
    const auto& c = cameras[i];
    const Eigen::Quaterniond q(c.Rwc);
    poses << i << ',' << c.center.x() << ',' << c.center.y() << ','
          << c.center.z() << ',' << q.x() << ',' << q.y() << ',' << q.z() << ','
          << q.w() << '\n';
  }
  for (const auto& f : frames)
    for (const auto& o : f.features)
      observations << o.camera << ' ' << o.point << ' ' << o.u << ' ' << o.v
                   << ' ' << o.depth << '\n';
}
void write_pair_results(const fs::path& output, int source,
                        const Pose& relative,
                        const std::vector<CommonFeature>& common) {
  std::ofstream setup(output / "pair_setup.txt");
  std::ofstream observations(output / "common_features.txt");
  if (!setup || !observations)
    throw std::runtime_error("Cannot write pair results");
  setup << "source_camera_id " << source << "\npaired_camera_id 5\n"
        << std::fixed << std::setprecision(6) << "relative_translation_m "
        << relative.tx << ' ' << relative.ty << ' ' << relative.tz << '\n'
        << "relative_rotation_deg_roll_pitch_yaw " << relative.roll << ' '
        << relative.pitch << ' ' << relative.yaw << '\n';
  observations
      << "# point_id u_ref v_ref depth_ref u_pair v_pair depth_pair angle_deg\n"
      << std::fixed << std::setprecision(6);
  for (const auto& f : common)
    observations << f.point << ' ' << f.reference.u << ' ' << f.reference.v
                 << ' ' << f.reference.depth << ' ' << f.paired.u << ' '
                 << f.paired.v << ' ' << f.paired.depth << ' ' << f.angle_deg
                 << '\n';
}
void write_all(const fs::path& output, const std::vector<Vec3>& points,
               const std::vector<Camera>& cameras,
               const std::vector<Frame>& frames, int pair_source,
               const Pose& relative) {
  write_landmarks(output, points);
  for (size_t i = 0; i < frames.size(); ++i)
    write_camera(output, frames[i], static_cast<int>(i));
  write_pose_and_observations(output, cameras, frames);
  if (pair_source >= 0)
    write_pair_results(output, pair_source, relative,
                       find_common(points, cameras, frames, pair_source));
}

void regenerate_points(int count, const std::vector<Camera>& sampling_cameras,
                       const Intrinsics& k, const std::vector<Camera>& cameras,
                       std::vector<Vec3>& points, std::vector<Frame>& frames) {
  auto generated = generate_points(count, sampling_cameras, k);
  std::vector<Frame> rendered;
  rendered.reserve(cameras.size());
  for (size_t i = 0; i < cameras.size(); ++i)
    rendered.push_back(
        render_frame(static_cast<int>(i), cameras[i], generated, k));
  points.swap(generated);
  frames.swap(rendered);
}
}  // namespace parallax_observation
