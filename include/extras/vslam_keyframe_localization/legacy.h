#ifndef VSLAM_EXTRAS_LEGACY_H_
#define VSLAM_EXTRAS_LEGACY_H_
#include <ceres/ceres.h>
#include <ceres/rotation.h>
#include <pangolin/pangolin.h>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <limits>
#include <map>
#include <numeric>
#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <opencv2/features2d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace fs = std::filesystem;
using Vec2 = Eigen::Vector2d;
using Vec3 = Eigen::Vector3d;
using Mat3 = Eigen::Matrix3d;
constexpr double kPi = 3.14159265358979323846;

struct Intrinsics {
  double fx = 500, fy = 500, cx = 320, cy = 240;
  int width = 640, height = 480;
  cv::Mat matrix() const {
    return (cv::Mat_<double>(3, 3) << fx, 0, cx, 0, fy, cy, 0, 0, 1);
  }
};

struct CameraCalibration {
  bool fixed = false;
  bool undistort = false;
  std::string name;
  Intrinsics intrinsics;
  cv::Mat distortion;
};

std::vector<double> yaml_array(const std::string& text, const std::string& key);

CameraCalibration load_camera_calibration(const fs::path& path);

CameraCalibration euroc_mh01_cam0_calibration();

struct Pose {
  Mat3 R = Mat3::Identity();  // world to camera
  Vec3 t = Vec3::Zero();
};

Vec3 center(const Pose& pose);
Pose pose_from_center(const Mat3& rotation, const Vec3& position);
Vec2 project(const Pose& pose, const Vec3& point, const Intrinsics& k,
             double* depth = nullptr);
Vec3 bearing_world(const Pose& pose, const cv::Point2f& pixel,
                   const Intrinsics& k);
double rotation_distance_deg(const Pose& first, const Pose& second);
Mat3 eigen_rotation(const cv::Mat& matrix);
cv::Mat cv_rotation(const Mat3& matrix);

struct Config {
  int local_ba_window = 3;
  int local_ba_iterations = 15;
  int reference_search_window = 5;
  int min_keyframe_gap = 1;
  int max_keyframe_gap = 3;
  int orb_features = 1600;
  int min_init_inliers = 20;
  int min_pnp_inliers = 12;
  double keyframe_translation = 1.4;
  double keyframe_rotation_deg = 12.0;
  double keyframe_parallax_deg = 1.5;
  double keyframe_tracking_ratio = 0.65;
  double descriptor_ratio = 0.78;
  double max_descriptor_distance = 70;
  double pnp_reprojection_px = 4.0;
  double triangulation_reprojection_px = 3.0;
  double triangulation_parallax_deg = 1.0;
};

struct FrameData {
  int id = -1;
  double stamp = 0;
  cv::Mat image;
  std::vector<cv::KeyPoint> keypoints;
  cv::Mat descriptors;
  std::vector<int> labels;  // Simulation-only ground-truth descriptor identity.
};

struct MapPoint {
  int id = -1;
  Vec3 xyz = Vec3::Zero();
  cv::Mat descriptor;
  std::map<int, int> observations;  // keyframe index -> feature index
};

struct Keyframe {
  int frame_id = -1;
  double stamp = 0;
  Pose pose;
  cv::Mat image;
  std::vector<cv::KeyPoint> keypoints;
  cv::Mat descriptors;
  std::vector<int> point_ids;
};

struct FrameRecord {
  int frame_id = -1;
  double stamp = 0;
  Pose pose;
  bool pose_valid = false;
  bool keyframe = false;
  int reference_keyframe = -1;
  int tracked = 0;
  int inliers = 0;
  int new_points = 0;
  int map_size = 0;
  int ba_window = 0;
  double pnp_rmse = 0;
  double ba_before = 0;
  double ba_after = 0;
  std::string status;
  std::string keyframe_reason;
};

struct ProcessResult {
  FrameRecord record;
  cv::Mat debug_image;
  std::vector<std::string> stages;
};

cv::Mat synthetic_descriptor(int id);

std::vector<FrameData> load_offline_frames(const fs::path& input);

std::vector<cv::DMatch> match_features(const FrameData& first,
                                       const FrameData& second,
                                       const Config& config);

bool triangulate(const Pose& first, const Pose& second, const cv::Point2f& a,
                 const cv::Point2f& b, const Intrinsics& k, Vec3& point);

double median(std::vector<double> values);

class KeyframeVslam {
 public:
  KeyframeVslam(fs::path output, Config config = Config{});

  void set_intrinsics(const Intrinsics& intrinsics);
  const Intrinsics& intrinsics() const { return intrinsics_; }
  Config& config() { return config_; }
  const Config& config() const { return config_; }
  const std::vector<MapPoint>& map_points() const { return map_; }
  const std::vector<Keyframe>& keyframes() const { return keyframes_; }
  const std::vector<FrameRecord>& records() const { return records_; }
  const ProcessResult& last_result() const { return last_result_; }
  bool initialized() const { return initialized_; }

  FrameData extract_ros_frame(int id, double stamp, const cv::Mat& image);

  ProcessResult process(const FrameData& frame);

  void reset();

 private:
  struct TrackState {
    Pose pose;
    std::vector<int> point_ids;
    int matches = 0, inliers = 0;
    double rmse = 0;
  };
  struct BAStats {
    int window = 0, points = 0, observations = 0;
    double before = 0, after = 0, cost = 0;
  };

  fs::path output_;
  Config config_;
  Intrinsics intrinsics_;
  cv::Ptr<cv::ORB> orb_;
  bool initialized_ = false;
  FrameData first_frame_;
  std::vector<MapPoint> map_;
  std::vector<Keyframe> keyframes_;
  std::vector<FrameRecord> records_;
  int next_map_id_ = 0;
  ProcessResult last_result_;

  ProcessResult record_failure(const FrameData& frame,
                               const std::string& status);

  ProcessResult initialize(const FrameData& frame);

  Keyframe make_keyframe(const FrameData& frame, const Pose& pose) const;

  bool valid_triangulation(const Pose& first, const Pose& second,
                           const cv::Point2f& a, const cv::Point2f& b,
                           Vec3& point) const;

  Pose predicted_pose() const;

  TrackState solve_map_pnp(const FrameData& frame) const;

  double tracked_parallax(const FrameData& frame, const TrackState& track,
                          const Keyframe& reference) const;

  int keyframe_index(int frame_id) const;

  bool should_insert_keyframe(const FrameData& frame, const TrackState& track,
                              std::string& reason, double& parallax) const;

  int choose_reference(const FrameData& frame, const Pose& pose,
                       double& selected_parallax, int& selected_matches) const;

  int expand_map(const FrameData& frame, const TrackState& track,
                 int reference_index);

  void update_map_descriptor(int point_id);

  double window_rmse(int begin, const std::vector<int>& points) const;

  BAStats local_bundle_adjustment();

  ProcessResult track(const FrameData& frame);

  cv::Mat annotate(const FrameData& frame, const FrameRecord& record,
                   const std::vector<int>& accepted) const;

  static std::string number(double value, int precision = 4);

  void write_outputs() const;
};
cv::Mat render_status(const KeyframeVslam& slam);
void draw_vslam_scene(const KeyframeVslam& slam);
void show_offline_viewer(KeyframeVslam& slam,
                         const std::vector<FrameData>& frames);
void validate_config(const Config& config);
int run_ros_mode(int argc, char** argv, KeyframeVslam& slam,
                 const std::string& image_topic,
                 const std::string& camera_info_topic,
                 const CameraCalibration& calibration, int frame_stride,
                 bool no_gui);

#endif
