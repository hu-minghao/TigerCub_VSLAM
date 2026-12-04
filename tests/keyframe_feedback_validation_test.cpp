#include <atomic>
#include <iostream>
#include <limits>
#include <optional>
#include <stdexcept>

#include "extras/vslam_keyframe_localization/bundle_worker.h"
#include "extras/vslam_keyframe_localization/local_mapping_backend.h"
using namespace keyframe;
namespace {
void Check(bool b, const char* m) {
  if (!b) throw std::runtime_error(m);
}
class CountingCamera final : public CameraModel {
 public:
  explicit CountingCamera(std::shared_ptr<const CameraModel> inner)
      : inner_(std::move(inner)) {}
  int width() const override { return inner_->width(); }
  int height() const override { return inner_->height(); }
  double theta_max() const override { return inner_->theta_max(); }
  bool project(const Eigen::Vector3d& p, Eigen::Vector2d& q) const override {
    return inner_->project(p, q);
  }
  bool unproject(const Eigen::Vector2d& p, Eigen::Vector3d& q) const override {
    ++calls;
    return !fail && inner_->unproject(p, q);
  }
  bool ProjectWithJacobian(const Eigen::Vector3d& p, Eigen::Vector2d& q,
                           Eigen::Matrix<double, 2, 3>& j) const override {
    return inner_->ProjectWithJacobian(p, q, j);
  }
  CameraCalibration calibration() const override {
    return reported_calibration.value_or(inner_->calibration());
  }
  mutable std::atomic<size_t> calls{0};
  bool fail = false;
  std::optional<CameraCalibration> reported_calibration;

 private:
  std::shared_ptr<const CameraModel> inner_;
};
struct Fixture {
  Camera camera{200, 200, 320, 240, .2};
  StereoConfig config;
  std::shared_ptr<CountingCamera> counter;
  SessionId session = NewObservationSession();
  std::shared_ptr<const StereoObservationGeometry> geometry;
  std::shared_ptr<const StereoFactorFactory> factory;
  std::vector<StereoFrame> frames;
  std::vector<Landmark> points;
  std::vector<int> keyframes{0, 1, 2};
  Fixture(int history = 0) {
    auto plain = std::make_shared<StereoModelContext>(camera, 640, 480);
    counter = std::make_shared<CountingCamera>(
        MakeCameraModel(plain->rig().left().calibration()));
    auto model = std::make_shared<StereoModelContext>(
        counter, counter, plain->bodyFromLeft(), plain->bodyFromRight());
    Check(model->fingerprint() == plain->fingerprint() &&
              model->canonicalRecord() == plain->canonicalRecord(),
          "decorator changed calibration identity");
    ImageGeometrySpec l;
    l.camera_id = 0;
    l.source_camera_id = 0;
    l.domain = MeasurementDomain::kRawSensorPixel;
    l.source_model = l.working_model =
        MakeCameraModel(model->rig().left().calibration());
    l.calibration_version = l.working_calibration_version =
        model->fingerprint();
    l.processing_version = "feedback-test";
    auto r = l;
    r.camera_id = 1;
    r.source_camera_id = 1;
    geometry = std::make_shared<StereoObservationGeometry>(
        camera, model, model, ImageGeometry(l), ImageGeometry(r));
    factory = std::make_shared<StereoFactorFactory>(camera, geometry, session);
    ObservationPublisher pub(session, geometry);
    for (int j = 0; j < 40; ++j)
      points.push_back(
          {Vector3((j % 8 - 4) * .12, (j / 8 - 2) * .13, 3 + .03 * j)});
    frames.resize(3);
    for (int i = 0; i < 3; ++i) {
      auto& f = frames[i];
      f.id = i;
      f.timestamp = 100 + i;
      f.keyframe = true;
      f.anchor = i;
      f.pose.translation.x() = .03 * i;
      for (int j = 0; j < 40; ++j) {
        auto v = f.pose.Transform(points[j].position);
        float x = camera.fx * v.x() / v.z() + camera.cx;
        float y = camera.fy * v.y() / v.z() + camera.cy;
        f.observations.push_back(
            {j, {x, y}, float(x - camera.fx * camera.baseline / v.z()), y});
      }
      pub.Stamp(f);
    }
    frames[2].pose.translation.x() += .02;
    for (int i = 0; i < history; ++i) {
      auto f = frames[0];
      f.id = static_cast<int>(frames.size());
      f.timestamp = 100 + f.id;
      f.keyframe = false;
      f.anchor = 0;
      for (auto& o : f.observations) o.binding.reset();
      pub.Stamp(f);
      frames.push_back(std::move(f));
    }
  }
  MapFeedbackTag Tag(LocalMappingBackend& b) {
    auto t = b.CurrentToken();
    return {t, t.reference_frame, t.reference_timestamp};
  }
};

struct Outcome {
  size_t calls;
  std::vector<StereoFrame> frames;
  std::vector<Landmark> points;
};
Outcome Apply(int history) {
  Fixture f(history);
  LocalMappingBackend b(f.camera, f.config, f.session, f.factory);
  b.Import(f.frames, f.points, f.keyframes);
  LocalMappingBackend legacy(f.camera, f.config, f.session, f.factory);
  legacy.Import(f.frames, f.points, f.keyframes);
  BundleWorker reference(f.camera, 2, 5, f.factory);
  Check(reference
            .SubmitTagged(legacy.Read().frames, legacy.Read().points,
                          legacy.Read().keyframes, f.Tag(legacy))
            .submitted,
        "legacy reference submit");
  reference.WaitUntilIdle();
  legacy.ApplyLegacyUpdate(
      "unchanged merge reference", [&](LocalMapWriteView map) {
        return reference
            .ApplyTagged(
                map.frames, map.points,
                [](const MapFeedbackTag&, std::string*) { return true; })
            .geometry_changed;
      });
  BundleWorker w(f.camera, 2, 5, f.factory);
  auto before = b.CurrentToken();
  Check(w.SubmitTagged(b.Read().frames, b.Read().points, b.Read().keyframes,
                       f.Tag(b))
            .submitted,
        "submit real job");
  w.WaitUntilIdle();
  f.counter->calls = 0;
  auto result = b.ApplyBundleFeedback(w);
  const size_t calls = f.counter->calls;
  Check(result.applied_previous && result.geometry_changed,
        "fixture must merge a changed real solve");
  Check(b.CurrentToken().geometry_generation == before.geometry_generation + 1,
        "changed solve advances once");
  Check(result.merged_frame_ids == std::vector<int>({1, 2}) &&
            result.merged_point_ids.size() == 40 &&
            result.validated_frames == 2 && result.validated_points == 40 &&
            result.validated_observations == 80 && calls == 160,
        "actual applied write set/validation counts mismatch");
  auto map = b.Read();
  const auto expected = legacy.Read();
  for (size_t i = 0; i < map.frames.size(); ++i) {
    Check(map.frames[i].pose.translation.isApprox(
              expected.frames[i].pose.translation, 1e-12) &&
              map.frames[i].pose.rotation.isApprox(
                  expected.frames[i].pose.rotation, 1e-12) &&
              map.frames[i].from_anchor.translation.isApprox(
                  expected.frames[i].from_anchor.translation, 1e-12) &&
              map.frames[i].from_anchor.rotation.isApprox(
                  expected.frames[i].from_anchor.rotation, 1e-12) &&
              map.frames[i].observations.size() ==
                  expected.frames[i].observations.size(),
          "trusted feedback differs from legacy merge geometry");
  }
  for (size_t i = 0; i < map.points.size(); ++i)
    Check(map.points[i].position.isApprox(expected.points[i].position, 1e-12),
          "trusted feedback differs from legacy merge point");
  for (int id : {0, 1, 2}) {
    Check(map.frames[id].observations.size() == 40,
          "unexpected fixture pruning");
    for (size_t j = 0; j < 40; ++j)
      Check(map.frames[id].observations[j].binding ==
                f.frames[id].observations[j].binding,
            "feedback changed binding");
  }
  return {calls, map.frames, map.points};
}
void InjectedModelValidation() {
  Camera camera{200, 200, 320, 240, .2};
  StereoModelContext plain(camera, 640, 480);
  auto valid = MakeCameraModel(plain.rig().left().calibration());
  const auto rejects = [&](std::shared_ptr<const CameraModel> left,
                           std::shared_ptr<const CameraModel> right) {
    bool rejected = false;
    try {
      StereoModelContext context(left, right, plain.bodyFromLeft(),
                                 plain.bodyFromRight());
    } catch (const std::exception&) {
      rejected = true;
    }
    Check(rejected, "injected camera accepted invalid metadata");
  };
  auto mismatch = std::make_shared<CountingCamera>(valid);
  auto bad = valid->calibration();
  bad.width -= 1;
  mismatch->reported_calibration = bad;
  rejects(mismatch, mismatch);
  rejects(nullptr, valid);
  rejects(valid, nullptr);
  for (int field = 0; field < 5; ++field) {
    auto model = std::make_shared<CountingCamera>(valid);
    bad = valid->calibration();
    if (field == 0) bad.intrinsics.clear();
    if (field == 1) bad.intrinsics.pop_back();
    if (field == 2)
      bad.intrinsics[0] = std::numeric_limits<double>::quiet_NaN();
    if (field == 3) bad.projection = static_cast<CameraProjection>(999);
    if (field == 4) bad.height = 0;
    model->reported_calibration = bad;
    rejects(model, valid);
    rejects(valid, model);
  }
}
void BoundedValidation() {
  auto small = Apply(0), large = Apply(120);
  std::cout << "unproject calls small=" << small.calls
            << " large=" << large.calls << '\n';
  Check(small.calls > 0 && small.calls == large.calls,
        "unrelated history increased actual measurement validation work");
  for (size_t i = 0; i < 3; ++i)
    Check(small.frames[i].pose.translation.isApprox(
              large.frames[i].pose.translation, 1e-12) &&
              small.frames[i].pose.rotation.isApprox(
                  large.frames[i].pose.rotation, 1e-12),
          "history changed merge pose");
  for (size_t i = 0; i < small.points.size(); ++i)
    Check(small.points[i].position.isApprox(large.points[i].position, 1e-12),
          "history changed merge point");
}
void RejectedAndNoopWork() {
  Fixture f(120);
  LocalMappingBackend b(f.camera, f.config, f.session, f.factory);
  b.Import(f.frames, f.points, f.keyframes);
  for (bool stale : {true, false}) {
    BundleWorker w(f.camera, 2, 0, f.factory);
    auto tag = f.Tag(b);
    if (stale) ++tag.source.geometry_generation;
    Check(w.SubmitTagged(b.Read().frames, b.Read().points, b.Read().keyframes,
                         tag)
              .submitted,
          "noop/stale fixture submit");
    w.WaitUntilIdle();
    auto before = b.CurrentToken();
    f.counter->calls = 0;
    auto result = b.ApplyBundleFeedback(w);
    Check(
        b.CurrentToken().revision == before.revision &&
            b.CurrentToken().geometry_generation == before.geometry_generation,
        "stale/noop advanced map version");
    if (stale)
      Check(result.stale_rejected == 1 && result.merged_frame_ids.empty() &&
                result.merged_point_ids.empty() && !result.validated_frames &&
                !result.validated_points && !result.validated_observations &&
                f.counter->calls == 0,
            "rejected solve reported writes/validation");
    else
      Check(result.applied_previous && !result.geometry_changed,
            "zero iteration fixture must be a consumed noop");
  }
}
void LegacyValidatesAllHistory() {
  Fixture f(120);
  LocalMappingBackend b(f.camera, f.config, f.session, f.factory);
  b.Import(f.frames, f.points, f.keyframes);
  f.counter->calls = 0;
  b.ApplyLegacyUpdate("arbitrary external geometry", [](LocalMapWriteView map) {
    map.points[0].position.x() += .01;
    return true;
  });
  Check(f.counter->calls == 9840,
        "legacy callback skipped historical measurement validation");
}
void InvalidSelectedMeasurementFences() {
  Fixture f;
  LocalMappingBackend b(f.camera, f.config, f.session, f.factory);
  b.Import(f.frames, f.points, f.keyframes);
  BundleWorker w(f.camera, 2, 5, f.factory);
  Check(w.SubmitTagged(b.Read().frames, b.Read().points, b.Read().keyframes,
                       f.Tag(b))
            .submitted,
        "invalid fixture submit");
  w.WaitUntilIdle();
  KeyframeProposal p;
  p.frame = f.frames.back();
  p.frame.id = 3;
  p.frame.timestamp = 103;
  p.source = b.CurrentToken();
  p.demand.requested = true;
  Check(b.Admit(p).ticket.has_value(), "pending fixture admission");
  f.counter->calls = 0;
  f.counter->fail = true;
  bool rejected = false;
  try {
    b.ApplyBundleFeedback(w);
  } catch (const std::invalid_argument&) {
    rejected = true;
  }
  Check(rejected && f.counter->calls > 0,
        "invalid selected measurement escaped");
  bool fenced = false;
  try {
    b.Read();
  } catch (const std::logic_error&) {
    fenced = true;
  }
  Check(fenced, "failed feedback did not fence owner");
  auto events = b.TakeEvents();
  Check(!events.empty() && events.back().stage == KeyframeStage::kCancelled,
        "failed feedback did not cancel pending ticket");
}
}  // namespace
int main() {
  try {
    InjectedModelValidation();
    BoundedValidation();
    RejectedAndNoopWork();
    LegacyValidatesAllHistory();
    InvalidSelectedMeasurementFences();
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
