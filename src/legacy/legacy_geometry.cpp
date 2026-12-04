#include "extras/vslam_keyframe_localization/legacy.h"

std::vector<double> yaml_array(const std::string& text,
                               const std::string& key) {
  const size_t key_position = text.find(key + ":");
  if (key_position == std::string::npos)
    throw std::runtime_error("Missing '" + key + "' in camera calibration");
  const size_t begin = text.find('[', key_position),
               end = text.find(']', begin);
  if (begin == std::string::npos || end == std::string::npos)
    throw std::runtime_error("Invalid array for '" + key +
                             "' in camera calibration");
  std::string values = text.substr(begin + 1, end - begin - 1);
  std::replace(values.begin(), values.end(), ',', ' ');
  std::istringstream stream(values);
  std::vector<double> result;
  for (double value; stream >> value;) result.push_back(value);
  return result;
}

CameraCalibration load_camera_calibration(const fs::path& path) {
  std::ifstream input(path);
  if (!input)
    throw std::runtime_error("Cannot open camera calibration: " +
                             path.string());
  const std::string text((std::istreambuf_iterator<char>(input)),
                         std::istreambuf_iterator<char>());
  const auto resolution = yaml_array(text, "resolution");
  const auto intrinsics = yaml_array(text, "intrinsics");
  const auto distortion = yaml_array(text, "distortion_coefficients");
  if (resolution.size() != 2 || intrinsics.size() != 4 || distortion.size() < 4)
    throw std::runtime_error(
        "Camera calibration arrays have unexpected sizes: " + path.string());
  CameraCalibration calibration;
  calibration.fixed = true;
  calibration.undistort = true;
  calibration.name = path.string();
  calibration.intrinsics = {intrinsics[0],
                            intrinsics[1],
                            intrinsics[2],
                            intrinsics[3],
                            static_cast<int>(resolution[0]),
                            static_cast<int>(resolution[1])};
  calibration.distortion = (cv::Mat_<double>(1, 4) << distortion[0],
                            distortion[1], distortion[2], distortion[3]);
  return calibration;
}

CameraCalibration euroc_mh01_cam0_calibration() {
  CameraCalibration calibration;
  calibration.fixed = true;
  calibration.undistort = true;
  calibration.name = "EuRoC MH_01 cam0";
  calibration.intrinsics = {458.654, 457.296, 367.215, 248.375, 752, 480};
  calibration.distortion = (cv::Mat_<double>(1, 4) << -0.28340811, 0.07395907,
                            0.00019359, 1.76187114e-05);
  return calibration;
}

Vec3 center(const Pose& pose) { return -pose.R.transpose() * pose.t; }

Pose pose_from_center(const Mat3& rotation, const Vec3& position) {
  return {rotation, -rotation * position};
}

Vec2 project(const Pose& pose, const Vec3& point, const Intrinsics& k,
             double* depth) {
  const Vec3 pc = pose.R * point + pose.t;
  if (depth) *depth = pc.z();
  return {k.fx * pc.x() / pc.z() + k.cx, k.fy * pc.y() / pc.z() + k.cy};
}

Vec3 bearing_world(const Pose& pose, const cv::Point2f& pixel,
                   const Intrinsics& k) {
  const Vec3 ray((pixel.x - k.cx) / k.fx, (pixel.y - k.cy) / k.fy, 1);
  return (pose.R.transpose() * ray).normalized();
}

double rotation_distance_deg(const Pose& first, const Pose& second) {
  return Eigen::AngleAxisd(first.R * second.R.transpose()).angle() * 180.0 /
         kPi;
}

Mat3 eigen_rotation(const cv::Mat& matrix) {
  Mat3 result;
  for (int row = 0; row < 3; ++row)
    for (int col = 0; col < 3; ++col)
      result(row, col) = matrix.at<double>(row, col);
  return result;
}

cv::Mat cv_rotation(const Mat3& matrix) {
  cv::Mat result(3, 3, CV_64F);
  for (int row = 0; row < 3; ++row)
    for (int col = 0; col < 3; ++col)
      result.at<double>(row, col) = matrix(row, col);
  return result;
}

bool triangulate(const Pose& first, const Pose& second, const cv::Point2f& a,
                 const cv::Point2f& b, const Intrinsics& k, Vec3& point) {
  Eigen::Matrix<double, 3, 4> p0, p1;
  p0.block<3, 3>(0, 0) = first.R;
  p0.col(3) = first.t;
  p1.block<3, 3>(0, 0) = second.R;
  p1.col(3) = second.t;
  const double ax = (a.x - k.cx) / k.fx, ay = (a.y - k.cy) / k.fy;
  const double bx = (b.x - k.cx) / k.fx, by = (b.y - k.cy) / k.fy;
  Eigen::Matrix4d system;
  system.row(0) = ax * p0.row(2) - p0.row(0);
  system.row(1) = ay * p0.row(2) - p0.row(1);
  system.row(2) = bx * p1.row(2) - p1.row(0);
  system.row(3) = by * p1.row(2) - p1.row(1);
  const Eigen::Vector4d homogeneous =
      system.jacobiSvd(Eigen::ComputeFullV).matrixV().col(3);
  if (std::abs(homogeneous.w()) < 1e-12) return false;
  point = homogeneous.head<3>() / homogeneous.w();
  return point.allFinite();
}

double median(std::vector<double> values) {
  if (values.empty()) return 0;
  const size_t middle = values.size() / 2;
  std::nth_element(values.begin(), values.begin() + middle, values.end());
  double result = values[middle];
  if (values.size() % 2 == 0) {
    std::nth_element(values.begin(), values.begin() + middle - 1, values.end());
    result = (result + values[middle - 1]) / 2;
  }
  return result;
}
