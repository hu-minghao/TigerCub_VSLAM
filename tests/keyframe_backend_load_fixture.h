#ifndef VSLAM_TESTS_BACKEND_LOAD_FIXTURE_H_
#define VSLAM_TESTS_BACKEND_LOAD_FIXTURE_H_
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <thread>

#include "extras/vslam_keyframe_localization/bundle_worker.h"
#include "extras/vslam_keyframe_localization/stereo_factor_factory.h"
#include "keyframe_frontend_fixture.h"
namespace backend_load_test {
using namespace keyframe;
using namespace std::chrono_literals;
using keyframe_test::Check;
// Decorates the real raw camera. MakeCost validates observations through
// unproject before Ceres is invoked, outside the worker's state mutex.
class GatedCamera final : public CameraModel {
 public:
  explicit GatedCamera(std::shared_ptr<const CameraModel> inner)
      : inner_(std::move(inner)) {}
  int width() const override { return inner_->width(); }
  int height() const override { return inner_->height(); }
  double theta_max() const override { return inner_->theta_max(); }
  CameraCalibration calibration() const override {
    return inner_->calibration();
  }
  bool project(const Eigen::Vector3d& p, Eigen::Vector2d& q) const override {
    return inner_->project(p, q);
  }
  bool ProjectWithJacobian(const Eigen::Vector3d& p, Eigen::Vector2d& q,
                           Eigen::Matrix<double, 2, 3>& j) const override {
    return inner_->ProjectWithJacobian(p, q, j);
  }
  bool unproject(const Eigen::Vector2d& p, Eigen::Vector3d& q) const override {
    {
      std::unique_lock<std::mutex> lock(mutex_);
      if (armed_ && std::this_thread::get_id() != bypass_) {
        entered_ = true;
        ready_.notify_all();
        ready_.wait(lock, [&] { return !armed_; });
        if (fail_) throw std::runtime_error("load test camera failure");
      }
    }
    return inner_->unproject(p, q);
  }
  void Arm(bool fail = false, std::thread::id bypass = {}) {
    std::lock_guard<std::mutex> lock(mutex_);
    armed_ = true;
    entered_ = false;
    fail_ = fail;
    bypass_ = bypass;
  }
  void WaitEntered() {
    std::unique_lock<std::mutex> lock(mutex_);
    Check(ready_.wait_for(lock, 5s, [&] { return entered_; }),
          "real worker never reached camera barrier");
  }
  void Release() {
    std::lock_guard<std::mutex> lock(mutex_);
    armed_ = false;
    ready_.notify_all();
  }

 private:
  std::shared_ptr<const CameraModel> inner_;
  mutable std::mutex mutex_;
  mutable std::condition_variable ready_;
  mutable bool armed_ = false, entered_ = false;
  bool fail_ = false;
  std::thread::id bypass_;
};
struct ReleaseGate {
  GatedCamera& camera;
  ~ReleaseGate() { camera.Release(); }
};
struct Fixture {
  Camera camera{200, 200, 320, 240, .2};
  SessionId session = NewObservationSession();
  std::shared_ptr<GatedCamera> gate;
  std::shared_ptr<const StereoFactorFactory> factory;
  std::vector<StereoFrame> frames;
  std::vector<Landmark> points;
  std::vector<int> keys{0, 1, 2};
  Fixture() {
    auto plain = std::make_shared<StereoModelContext>(camera, 640, 480);
    gate = std::make_shared<GatedCamera>(
        MakeCameraModel(plain->rig().left().calibration()));
    auto model = std::make_shared<StereoModelContext>(
        gate, gate, plain->bodyFromLeft(), plain->bodyFromRight());
    ImageGeometrySpec left;
    left.camera_id = left.source_camera_id = 0;
    left.domain = MeasurementDomain::kRawSensorPixel;
    left.source_model = left.working_model =
        MakeCameraModel(model->rig().left().calibration());
    left.calibration_version = left.working_calibration_version =
        model->fingerprint();
    left.processing_version = "bundle-load-test";
    auto right = left;
    right.camera_id = right.source_camera_id = 1;
    auto geometry = std::make_shared<StereoObservationGeometry>(
        camera, model, model, ImageGeometry(left), ImageGeometry(right));
    factory = std::make_shared<StereoFactorFactory>(camera, geometry, session);
    ObservationPublisher publisher(session, geometry);
    for (int j = 0; j < 40; ++j)
      points.push_back(
          {Vector3((j % 8 - 4) * .12, (j / 8 - 2) * .13, 3 + .03 * j)});
    frames.resize(3);
    for (int i = 0; i < 3; ++i) {
      auto& frame = frames[i];
      frame.id = frame.anchor = i;
      frame.timestamp = 100 + i;
      frame.keyframe = true;
      frame.pose.translation.x() = .03 * i;
      for (int j = 0; j < 40; ++j) {
        const auto p = frame.pose.Transform(points[j].position);
        const float x = camera.fx * p.x() / p.z() + camera.cx;
        const float y = camera.fy * p.y() / p.z() + camera.cy;
        frame.observations.push_back(
            {j, {x, y}, float(x - camera.fx * camera.baseline / p.z()), y});
      }
      publisher.Stamp(frame);
    }
    frames[2].pose.translation.x() += .02;
  }
};
}  // namespace backend_load_test
#endif
