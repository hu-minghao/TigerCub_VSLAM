#include <algorithm>
#include <iostream>
#include <stdexcept>

#include "extras/vslam_keyframe_localization/bundle_worker.h"
#include "extras/vslam_keyframe_localization/stereo_factor_factory.h"
#include "extras/vslam_keyframe_localization/stereo_joint.h"
using namespace keyframe;
namespace {
void Check(bool b, const char* message) {
  if (!b) throw std::runtime_error(message);
}
std::shared_ptr<const StereoObservationGeometry> Geometry(bool raw = true) {
  Camera c{200, 200, 320, 240, .2};
  auto context = std::make_shared<StereoModelContext>(c, 640, 480);
  auto model = MakeCameraModel(context->rig().left().calibration());
  ImageGeometrySpec l;
  l.camera_id = raw ? 0 : 2;
  l.source_camera_id = 0;
  l.domain = raw ? MeasurementDomain::kRawSensorPixel
                 : MeasurementDomain::kRectifiedPixel;
  l.source_model = model;
  l.working_model = model;
  l.calibration_version = context->fingerprint();
  l.working_calibration_version = context->fingerprint();
  l.processing_version = "test";
  auto r = l;
  r.camera_id = raw ? 1 : 3;
  r.source_camera_id = 1;
  return std::make_shared<StereoObservationGeometry>(
      c, context, context, ImageGeometry(l), ImageGeometry(r));
}

struct Scene {
  std::vector<StereoFrame> frames;
  std::vector<Landmark> points;
  std::shared_ptr<const StereoFactorFactory> factory;
};
Scene MakeScene(bool raw, double left_sigma, double right_sigma, bool biased) {
  auto g = Geometry(raw);
  auto session = NewObservationSession();
  StereoNoiseConfig cfg;
  cfg.left = {left_sigma, left_sigma, 0};
  cfg.right = {right_sigma, right_sigma, 0};
  auto noise = std::make_shared<ObservationNoise>(
      cfg, raw ? "raw_sensor_pixel" : "rectified_pixel");
  Scene scene;
  scene.factory =
      std::make_shared<StereoFactorFactory>(g->camera(), g, session, noise);
  ObservationPublisher pub(session, g, noise);
  for (int i = 0; i < 80; ++i)
    scene.points.push_back(
        {Vector3((i % 10 - 5) * .13, (i / 10 - 4) * .12, 2.5 + .08 * i)});
  for (int i = 0; i < 9; ++i) {
    StereoFrame frame;
    frame.id = frame.timestamp = i;
    frame.keyframe = true;
    frame.pose.translation = Vector3(.03 * i, .005 * i, 0);
    for (int j = 0; j < 80; ++j) {
      Eigen::Vector2d l, r;
      auto local = frame.pose.Transform(scene.points[j].position);
      Check(g->workingModel()->rig().ProjectLeft(local, l) &&
                g->workingModel()->rig().ProjectRight(local, r),
            "scene projection");
      if (biased) {
        r.x() += .8;
        if (raw) r.y() += .5;
      }
      frame.observations.push_back(
          {j, {float(l.x()), float(l.y())}, float(r.x()), float(r.y())});
    }
    pub.Stamp(frame);
    scene.frames.push_back(frame);
  }
  return scene;
}
bool Has(const StereoFrame& f, int point) {
  return std::any_of(f.observations.begin(), f.observations.end(),
                     [&](const Observation& o) { return o.point == point; });
}
void PoseEffect(bool raw) {
  auto left = MakeScene(raw, .4, 4, true);
  auto right = MakeScene(raw, 4, .4, true);
  auto a = left.frames.back(), b = right.frames.back();
  cv::setRNGSeed(7);
  Check(StereoOptimizer(left.factory->geometry()->camera(), left.factory)
            .Track(a, left.points),
        "left weighted pose solve");
  cv::setRNGSeed(7);
  Check(StereoOptimizer(right.factory->geometry()->camera(), right.factory)
            .Track(b, right.points),
        "right weighted pose solve");
  const double change = (a.pose.translation - b.pose.translation).norm();
  std::cout << "pose raw=" << raw << " translation change=" << change << '\n';
  Check(change > 1e-4, "pixel noise did not change actual pose optimization");
}
std::vector<int> Ids(const StereoFrame& frame) {
  std::vector<int> ids;
  for (const auto& o : frame.observations) ids.push_back(o.point);
  return ids;
}
void Masks(bool raw) {
  std::vector<std::vector<int>> sync_masks;
  for (double sigma : {.4, 30.}) {
    auto scene = MakeScene(raw, 1, sigma, false);
    if (raw)
      scene.frames.back().observations[0].right_y += 15;
    else
      scene.frames.back().observations[0].right += 15;
    auto worker_frames = scene.frames;
    auto worker_points = scene.points;
    std::vector<int> keyframes{0, 1, 2, 3, 4, 5, 6, 7, 8};
    StereoOptimizer(scene.factory->geometry()->camera(), scene.factory)
        .Bundle(scene.frames, scene.points, keyframes, 2, 10);
    sync_masks.push_back(Ids(scene.frames.back()));
    BundleWorker worker(scene.factory->geometry()->camera(), 2, 10,
                        scene.factory);
    Check(worker.Submit(worker_frames, worker_points, keyframes).submitted,
          "noise worker submit");
    Check(worker.Finish(worker_frames, worker_points).applied_previous,
          "noise worker finish");
    Check(Ids(worker_frames.back()) == sync_masks.back(),
          "async actual worker keep mask differs from synchronous BA");
    std::cout << "BA raw=" << raw << " sigma=" << sigma
              << " sync/async keep=" << scene.frames.back().observations.size()
              << '\n';
  }
  Check(std::find(sync_masks[0].begin(), sync_masks[0].end(), 0) ==
            sync_masks[0].end(),
        "tight noise kept outlier");
  Check(std::find(sync_masks[1].begin(), sync_masks[1].end(), 0) !=
            sync_masks[1].end(),
        "large noise removed plausible outlier");
}
void JointInjection() {
  for (double sigma : {.4, 30.}) {
    auto scene = MakeScene(false, 1, sigma, false);
    scene.frames.back().observations[0].right += 15;
    JointStereoOptimizer(scene.factory->geometry()->camera(), scene.factory)
        .Optimize(scene.frames, scene.points, 7, 10);
    Check(Has(scene.frames.back(), 0) == (sigma > 1),
          "joint solver ignored bound factory costs/gate");
    std::cout << "joint sigma=" << sigma
              << " keep=" << scene.frames.back().observations.size() << '\n';
  }
}
}  // namespace
int main() {
  for (bool raw : {false, true}) {
    PoseEffect(raw);
    Masks(raw);
  }
  JointInjection();
}
