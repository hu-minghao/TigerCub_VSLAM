#include <iostream>
#include <opencv2/imgproc.hpp>
#include <stdexcept>

#include "extras/vslam_keyframe_localization/cross_keyframe_landmarks.h"
#include "extras/vslam_keyframe_localization/stereo_factor_factory.h"

namespace {
using namespace keyframe;
void Check(bool ok, const char* message) {
  if (!ok) throw std::runtime_error(message);
}
StereoFactorFactory Factory(bool raw) {
  auto model = std::make_shared<StereoModelContext>(
      Camera{210, 210, 320, 240, .2}, 640, 480);
  if (raw) {
    CameraCalibration calibration{CameraProjection::kKannalaBrandt4,
                                  640,
                                  480,
                                  {110, 110, 320, 240},
                                  {0, 0, 0, 0}};
    Eigen::Matrix4d left = Eigen::Matrix4d::Identity(), right = left;
    right(0, 3) = .2;
    model = std::make_shared<StereoModelContext>(calibration, calibration, left,
                                                 right);
  }
  ImageGeometrySpec left;
  left.camera_id = raw ? 0 : 2;
  left.domain = raw ? MeasurementDomain::kRawSensorPixel
                    : MeasurementDomain::kRectifiedPixel;
  left.source_model = left.working_model =
      MakeCameraModel(model->rig().left().calibration());
  left.calibration_version = left.working_calibration_version =
      model->fingerprint();
  left.processing_version = "cross-kf-test";
  auto right = left;
  right.source_camera_id = 1;
  right.camera_id = raw ? 1 : 3;
  const auto geometry = std::make_shared<StereoObservationGeometry>(
      model->nominalCamera(), model, model, ImageGeometry(left),
      ImageGeometry(right));
  return StereoFactorFactory(model->nominalCamera(), geometry,
                             NewObservationSession());
}
cv::Point2f Pixel(const StereoFactorFactory& f, const CameraPose& pose,
                  const Vector3& point) {
  Eigen::Vector2d pixel;
  Check(f.geometry()->workingModel()->rig().ProjectLeft(pose.Transform(point),
                                                        pixel),
        "fixture projection");
  return {float(pixel.x()), float(pixel.y())};
}
void Geometry(bool raw) {
  const auto factory = Factory(raw);
  CameraPose first, second;
  second.translation.x() = -.4;
  const Vector3 world = raw ? Vector3(0, 2, -1) : Vector3(.3, .2, 4);
  const auto a = Pixel(factory, first, world);
  const auto b = Pixel(factory, second, world);
  const auto candidate = TriangulateCrossKeyframe(factory, first, second, a, b);
  Check(candidate && (candidate->world - world).norm() < .001 &&
            candidate->relative_sigma > 0,
        "two-view geometry failed");
  Check(!TriangulateCrossKeyframe(factory, first, first, a, a),
        "zero baseline accepted");
  Check(!TriangulateCrossKeyframe(factory, first, second, a,
                                  b + cv::Point2f(0, 26)),
        "inconsistent match accepted");
  Check(!TriangulateCrossKeyframe(factory, first, second, b, a),
        "negative ray range accepted");
}
void Match() {
  const auto factory = Factory(false);
  cv::Mat host_image(480, 640, CV_8U), current_image;
  cv::RNG rng(143);
  rng.fill(host_image, cv::RNG::UNIFORM, 0, 256);
  cv::GaussianBlur(host_image, host_image, {3, 3}, .65);
  const cv::Matx23d warp{1, 0, -12, 0, 1, 0};
  cv::warpAffine(host_image, current_image, warp, host_image.size());
  StereoFrame host, current;
  host.keyframe = current.keyframe = true;
  host.timestamp = 1000000000;
  current.id = 1;
  current.timestamp = 1400000000;
  current.pose.translation.x() = -12.0 * 4 / 210;
  CrossKeyframeTracker tracker;
  tracker.Remember(host_image, host);
  const auto matches =
      tracker.Propose(current_image, current, {host}, {}, factory);
  Check(matches.size() >= 12 && matches.size() <= 24,
        "actual LK matching did not provide bounded two-view points");
  for (const auto& m : matches)
    Check(m.host == 0 && cv::norm(m.current_pixel - m.host_pixel -
                                  cv::Point2f(-12, 0)) < .2,
          "incorrect cross-keyframe match");
  Check(tracker.statistics().attempted >= matches.size() &&
            tracker.statistics().triangulated == matches.size(),
        "matching statistics inconsistent");
}
void Link() {
  const auto factory = Factory(false);
  cv::Mat host_image(480, 640, CV_8U), current_image;
  cv::RNG rng(92);
  rng.fill(host_image, cv::RNG::UNIFORM, 0, 256);
  cv::GaussianBlur(host_image, host_image, {3, 3}, .65);
  cv::warpAffine(host_image, current_image, cv::Matx23d{1, 0, -10, 0, 1, 0},
                 host_image.size());
  StereoFrame host, current;
  host.keyframe = current.keyframe = true;
  host.timestamp = 1000000000;
  current.id = 1;
  current.timestamp = 1500000000;
  // Deliberately leave 1 px pose error. A fabricated projected measurement
  // would differ from the observed image shift.
  current.pose.translation.x() = -9.0 * 4 / 210;
  std::vector<Landmark> points;
  for (int y : {120, 190, 260, 320})
    for (int x : {150, 210, 270, 330, 390, 450}) {
      const Vector3 world((x - 320.) * 4 / 210, (y - 240.) * 4 / 210, 4.);
      const int id = static_cast<int>(points.size());
      points.push_back({world});
      host.observations.push_back(
          {id, Pixel(factory, host.pose, world), -1, -1});
    }
  current.observations.push_back(
      {0, host.observations[0].pixel - cv::Point2f(10, 0), -1, -1});
  CrossKeyframeTracker tracker;
  tracker.Remember(host_image, host);
  const auto links =
      tracker.ProposeLinks(current_image, current, {host}, points, factory);
  Check(links.size() >= 12 && links.size() <= 23,
        "supplement links did not recover missing existing points");
  for (const auto& link : links)
    Check(link.host == 0 && link.point > 0 &&
              cv::norm(link.current_pixel -
                       host.observations.at(link.point).pixel +
                       cv::Point2f(10, 0)) < .2,
          "supplement link reused existing ID or returned a projected pixel");
  Check(tracker.link_statistics().matched == links.size() &&
            tracker.link_statistics().attempted <= 192,
        "supplement link budget/statistics inconsistent");
}

}  // namespace

int main() {
  try {
    cv::setNumThreads(1);
    Geometry(false);
    Geometry(true);
    Match();
    Link();
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
