#ifndef PARALLAX_OBSERVATION_SCENE_H_
#define PARALLAX_OBSERVATION_SCENE_H_

#include <filesystem>
#include <opencv2/core.hpp>
#include <vector>

#include "01_geometry.h"

namespace parallax_observation {
namespace fs = std::filesystem;
struct Observation {
  int camera, point;
  double u, v, depth;
};
struct Frame {
  cv::Mat image, marked, rgb;
  std::vector<Observation> features;
};
struct CommonFeature {
  int point;
  Observation reference, paired;
  double angle_deg;
};

cv::Scalar point_color(double depth);
std::vector<Vec3> generate_points(int count, const std::vector<Camera>& cameras,
                                  const Intrinsics& k);
Frame render_frame(int camera_id, const Camera& camera,
                   const std::vector<Vec3>& points, const Intrinsics& k);
void regenerate_points(int count, const std::vector<Camera>& sampling_cameras,
                       const Intrinsics& k, const std::vector<Camera>& cameras,
                       std::vector<Vec3>& points, std::vector<Frame>& frames);
std::vector<CommonFeature> find_common(const std::vector<Vec3>& points,
                                       const std::vector<Camera>& cameras,
                                       const std::vector<Frame>& frames,
                                       int source);
void write_camera(const fs::path& output, const Frame& frame, int camera_id);
void write_pose_and_observations(const fs::path& output,
                                 const std::vector<Camera>& cameras,
                                 const std::vector<Frame>& frames);
void write_pair_results(const fs::path& output, int source,
                        const Pose& relative,
                        const std::vector<CommonFeature>& common);
void write_all(const fs::path& output, const std::vector<Vec3>& points,
               const std::vector<Camera>& cameras,
               const std::vector<Frame>& frames, int pair_source = -1,
               const Pose& relative = Pose{0, 0, 0, 0, 0, 0});
void show_pangolin(const fs::path& output, const Intrinsics& k,
                   std::vector<Vec3>& points, const std::vector<Pose>& initial,
                   std::vector<Pose>& poses, std::vector<Camera>& cameras,
                   std::vector<Frame>& frames, int pair_source, Pose relative);
}  // namespace parallax_observation
#endif
