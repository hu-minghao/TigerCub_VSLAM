#include <Eigen/Geometry>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "extras/vslam_keyframe_localization/camera_model.h"
using keyframe::CameraCalibration;
using keyframe::CameraProjection;
using keyframe::MakeCameraModel;
void Check(bool ok) {
  if (!ok) throw std::runtime_error("camera abstraction regression");
}
int main() {
  for (auto type : {CameraProjection::kPinhole, CameraProjection::kRadTan,
                    CameraProjection::kKannalaBrandt4}) {
    CameraCalibration c{type,
                        640,
                        480,
                        {400, 420, 320, 240},
                        type == CameraProjection::kPinhole
                            ? std::vector<double>{}
                            : std::vector<double>{.01, -.001, .0002, -.0001}};
    auto cam = MakeCameraModel(c);
    for (Eigen::Vector3d p :
         {Eigen::Vector3d(0, 0, 2), Eigen::Vector3d(.8, -.4, 2)}) {
      Eigen::Vector2d uv;
      Eigen::Vector3d ray;
      Eigen::Matrix<double, 2, 3> j;
      Check(cam->ProjectWithJacobian(p, uv, j) && cam->unproject(uv, ray));
      Check((ray - p.normalized()).norm() < 1e-8);
      for (int k = 0; k < 3; ++k) {
        auto a = p;
        auto b = p;
        a[k] += 1e-6;
        b[k] -= 1e-6;
        Eigen::Vector2d x, y;
        Check(cam->project(a, x) && cam->project(b, y));
        Check(((x - y) / 2e-6 - j.col(k)).norm() < 1e-4);
      }
      if (type == CameraProjection::kPinhole)
        Check((uv - Eigen::Vector2d(400 * p.x() / p.z() + 320,
                                    420 * p.y() / p.z() + 240))
                  .norm() < 1e-10);
    }
    // Reject invalid directions and pixels across all public model operations.
    Eigen::Vector2d invalid_pixel;
    Eigen::Vector3d invalid_ray;
    Eigen::Matrix<double, 2, 3> invalid_jacobian;
    for (double value : {std::numeric_limits<double>::quiet_NaN(),
                         std::numeric_limits<double>::infinity()}) {
      Check(!cam->project(Eigen::Vector3d(value, 0, 1), invalid_pixel));
      Check(!cam->ProjectWithJacobian(Eigen::Vector3d(value, 0, 1),
                                      invalid_pixel, invalid_jacobian));
      Check(!cam->unproject(Eigen::Vector2d(value, 0), invalid_ray));
    }
    Check(!cam->project(Eigen::Vector3d::Zero(), invalid_pixel));
    Check(!cam->ProjectWithJacobian(Eigen::Vector3d::Zero(), invalid_pixel,
                                    invalid_jacobian));
    Check(!cam->project(Eigen::Vector3d(0, 0, -1), invalid_pixel));
    Check(!cam->ProjectWithJacobian(Eigen::Vector3d(0, 0, -1), invalid_pixel,
                                    invalid_jacobian));
    Eigen::Vector2d uv;
    Check(!cam->project(
        Eigen::Vector3d(std::numeric_limits<double>::quiet_NaN(), 0, 1), uv));
  }
  CameraCalibration pin{
      CameraProjection::kPinhole, 640, 480, {400, 420, 320, 240}, {}};
  CameraCalibration fish{CameraProjection::kKannalaBrandt4,
                         640,
                         480,
                         {380, 390, 300, 220},
                         {.01, .001, 0, 0}};
  auto l = MakeCameraModel(pin);
  Eigen::Vector3d out;
  Eigen::Vector2d a;
  Check(!l->project(Eigen::Vector3d(0, 0, -1), a));
  Check(!l->project(Eigen::Vector3d::Zero(), a));
  CameraCalibration folded{
      CameraProjection::kRadTan, 640, 480, {400, 400, 320, 240}, {-1, 0, 0, 0}};
  auto inverse = MakeCameraModel(folded);
  Check(!inverse->unproject(Eigen::Vector2d(520, 240), out));
  Check(!inverse->unproject(
      Eigen::Vector2d(std::numeric_limits<double>::quiet_NaN(), 0), out));
  // The fold and the disconnected outer branch cannot represent unique rays.
  const double boundary = 1 / std::sqrt(3.0);
  if (inverse->project(Eigen::Vector3d(.8, 0, 1), a))
    throw std::runtime_error("folded ray accepted");
  Eigen::Matrix<double, 2, 3> jacobian;
  Check(!inverse->ProjectWithJacobian(Eigen::Vector3d(.8, 0, 1), a, jacobian));
  Check(!inverse->project(Eigen::Vector3d(boundary, 0, 1), a));
  Check(!inverse->project(Eigen::Vector3d(boundary * (1 + 1e-12), 0, 1), a));
  Check(!inverse->project(Eigen::Vector3d(2, 0, 1), a));
  Check(inverse->project(Eigen::Vector3d(boundary * .99, 0, 1), a));
  Check(inverse->unproject(a, out));
  Check((out - Eigen::Vector3d(boundary * .99, 0, 1).normalized()).norm() <
        1e-8);
  CameraCalibration euroc{
      CameraProjection::kRadTan,
      752,
      480,
      {458.654, 457.296, 367.215, 248.375},
      {-0.28340811, 0.07395907, 0.00019359, 1.76187114e-05}};
  auto mh = MakeCameraModel(euroc);
  for (auto pixel :
       {Eigen::Vector2d(0, 0), Eigen::Vector2d(751, 0), Eigen::Vector2d(0, 479),
        Eigen::Vector2d(751, 479), Eigen::Vector2d(400, 300)}) {
    Check(mh->unproject(pixel, out));
    Check(mh->project(out, a));
    Check((a - pixel).norm() < 1e-7);
  }
  CameraCalibration positive{
      CameraProjection::kRadTan, 640, 480, {1, 1, 0, 0}, {1, -0.01, 0, 0}};
  auto pos = MakeCameraModel(positive);
  Eigen::Vector3d large(2.5, 0, 1);
  Check(pos->project(large, a));
  Check(a.x() > std::tan(pos->theta_max()));
  Check(pos->unproject(a, out));
  Check((out - large.normalized()).norm() < 1e-8);
  CameraCalibration plain{
      CameraProjection::kPinhole, 640, 480, {1, 1, 0, 0}, {}};
  auto extreme = MakeCameraModel(plain);
  bool ok = extreme->unproject(Eigen::Vector2d(1e200, 0), out);
  Check(!ok || (out.allFinite() && std::abs(out.stableNorm() - 1) < 1e-12));
  CameraCalibration tiny_domain{
      CameraProjection::kRadTan, 640, 480, {1, 1, 0, 0}, {-1e300, 0, 0, 0}};
  auto tiny = MakeCameraModel(tiny_domain);
  Check(std::abs(tiny->theta_max() / (1 / std::sqrt(3e300)) - 1) < 1e-12);
  Check(tiny->project(Eigen::Vector3d(1e-151, 0, 1), a));
  Check(!tiny->project(Eigen::Vector3d(1e-150, 0, 1), a));
  CameraCalibration nonfinite = pin;
  nonfinite.intrinsics[2] = std::numeric_limits<double>::infinity();
  bool rejected = false;
  try {
    MakeCameraModel(nonfinite);
  } catch (const std::exception&) {
    rejected = true;
  }
  Check(rejected);
  nonfinite = pin;
  nonfinite.width = 0;
  rejected = false;
  try {
    MakeCameraModel(nonfinite);
  } catch (const std::exception&) {
    rejected = true;
  }
  Check(rejected);
  pin.intrinsics.pop_back();
  bool threw = false;
  try {
    MakeCameraModel(pin);
  } catch (const std::exception&) {
    threw = true;
  }
  Check(threw);
  fish.distortion.pop_back();
  threw = false;
  try {
    MakeCameraModel(fish);
  } catch (const std::exception&) {
    threw = true;
  }
  Check(threw);
}
