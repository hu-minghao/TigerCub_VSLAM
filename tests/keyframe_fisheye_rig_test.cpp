#include <Eigen/Geometry>
#include <cmath>
#include <stdexcept>

#include "extras/vslam_keyframe_localization/fisheye/camera_model.h"
#include "extras/vslam_keyframe_localization/stereo_camera_rig.h"
using keyframe::StereoCameraRig;
using keyframe::fisheye::KannalaBrandt4;
void Check(bool b) {
  if (!b) throw std::runtime_error("fisheye rig regression");
}
void MixedModels() {
  using keyframe::CameraCalibration;
  using keyframe::CameraProjection;
  const auto left = keyframe::MakeCameraModel(
      {CameraProjection::kPinhole, 640, 480, {400, 420, 320, 240}, {}});
  const auto right =
      keyframe::MakeCameraModel({CameraProjection::kKannalaBrandt4,
                                 640,
                                 480,
                                 {380, 390, 300, 220},
                                 {.01, .001, 0, 0}});
  const Eigen::Matrix3d rotation =
      Eigen::AngleAxisd(.12, Eigen::Vector3d::UnitY()).toRotationMatrix();
  StereoCameraRig rig(left, right, rotation, Eigen::Vector3d(-.2, .03, .01));
  const Eigen::Vector3d point(.8, .3, 3);
  Eigen::Vector2d a, b;
  Eigen::Vector3d out;
  Check(rig.ProjectLeft(point, a) && rig.ProjectRight(point, b));
  Check(rig.EpipolarResidual(a, b) < 1e-12);
  Check(rig.Triangulate(a, b, .1, 10, out) && (out - point).norm() < 1e-8);
}
int main() {
  MixedModels();
  KannalaBrandt4 left({400, 420, 320, 240, .02, -.001, 0, 0, 640, 480});
  KannalaBrandt4 right({380, 390, 300, 220, .01, .001, 0, 0, 640, 480});
  Eigen::Matrix3d r =
      Eigen::AngleAxisd(.12, Eigen::Vector3d::UnitY()).toRotationMatrix();
  StereoCameraRig rig(std::make_shared<KannalaBrandt4>(left),
                      std::make_shared<KannalaBrandt4>(right), r,
                      Eigen::Vector3d(-.2, .03, .01));
  for (Eigen::Vector3d point :
       {Eigen::Vector3d(.8, .3, 3), Eigen::Vector3d(2, .2, -.4)}) {
    Eigen::Vector2d l, rr;
    Eigen::Vector3d result;
    Check(rig.ProjectLeft(point, l) && rig.ProjectRight(point, rr));
    Check(rig.EpipolarResidual(l, rr) < 1e-12);
    Check(rig.Triangulate(l, rr, .1, 10, result));
    Check((result - point).norm() < 1e-8);
    Check(!rig.Triangulate(l, rr, .01, .1, result));
    Eigen::Vector2d wrong;
    Check(rig.ProjectRight(-point, wrong));
    Check(!rig.Triangulate(l, wrong, .1, 100, result));
  }
  Eigen::Vector3d d(.2, .3, 1);
  Eigen::Vector2d l, rr;
  Eigen::Vector3d result;
  Check(left.project(d, l) && right.project(r * d, rr));
  Check(!rig.Triangulate(l, rr, .1, 100, result));
  // Subpixel vertical noise at a short baseline must remain usable.
  StereoCameraRig short_rig(std::make_shared<KannalaBrandt4>(left),
                            std::make_shared<KannalaBrandt4>(right), r,
                            Eigen::Vector3d(-.045, .002, .001));
  const Eigen::Vector3d scene(.3, -.15, 2.0);
  Check(short_rig.ProjectLeft(scene, l) && short_rig.ProjectRight(scene, rr));
  const Eigen::Vector2d noisy_left = l + Eigen::Vector2d(.3, -.4);
  const Eigen::Vector2d noisy_right = rr + Eigen::Vector2d(-.3, .4);
  if (!short_rig.Triangulate(noisy_left, noisy_right, .1, 10, result))
    throw std::runtime_error("subpixel short-baseline correspondence rejected");
  Eigen::Vector2d pl, pr;
  Check(short_rig.ProjectLeft(result, pl) &&
        short_rig.ProjectRight(result, pr));
  Check((pl - noisy_left).norm() <= 3.5 && (pr - noisy_right).norm() <= 3.5);
  Check(!short_rig.Triangulate(l, rr + Eigen::Vector2d(0, 20), .1, 10, result));

  // The left ray reaches the right camera origin at zero range.
  StereoCameraRig zero_rig(std::make_shared<KannalaBrandt4>(left),
                           std::make_shared<KannalaBrandt4>(right),
                           Eigen::Matrix3d::Identity(),
                           Eigen::Vector3d(-.2, 0, 0));
  Check(left.project(Eigen::Vector3d::UnitZ(), l));
  Check(right.project(Eigen::Vector3d(-1, 0, 0), rr));
  if (zero_rig.Triangulate(l, rr, 0, 10, result))
    throw std::runtime_error("zero left range accepted");
}
