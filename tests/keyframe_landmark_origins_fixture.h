#ifndef VSLAM_TESTS_KEYFRAME_LANDMARK_ORIGINS_FIXTURE_H_
#define VSLAM_TESTS_KEYFRAME_LANDMARK_ORIGINS_FIXTURE_H_

#include <stdexcept>

#include "extras/vslam_keyframe_localization/local_mapping_backend.h"

namespace origins_test {
using namespace keyframe;
inline void Check(bool value, const char* message) {
  if (!value) throw std::runtime_error(message);
}
template <class F>
void Reject(F call) {
  bool rejected = false;
  try {
    call();
  } catch (const std::exception&) {
    rejected = true;
  }
  Check(rejected, "invalid origins owner operation accepted");
}
struct Fixture {
  Camera camera{200, 200, 320, 240, .2};
  StereoConfig config;
  SessionId session = NewObservationSession();
  std::shared_ptr<const StereoFactorFactory> factory;
  explicit Fixture(bool raw = false) {
    auto model = std::make_shared<StereoModelContext>(camera, 640, 480);
    if (raw) {
      CameraCalibration calibration{CameraProjection::kKannalaBrandt4,
                                    640,
                                    480,
                                    {200, 200, 320, 240},
                                    {.01, .001, 0, 0}};
      Eigen::Matrix4d left = Eigen::Matrix4d::Identity(), right = left;
      right(0, 3) = .2;
      model = std::make_shared<StereoModelContext>(calibration, calibration,
                                                   left, right);
      camera = model->nominalCamera();
    }
    ImageGeometrySpec left;
    left.camera_id = raw ? 0 : 2;
    left.source_camera_id = 0;
    left.domain = raw ? MeasurementDomain::kRawSensorPixel
                      : MeasurementDomain::kRectifiedPixel;
    left.source_model = left.working_model =
        MakeCameraModel(model->rig().left().calibration());
    left.calibration_version = left.working_calibration_version =
        model->fingerprint();
    left.processing_version = "origin-test";
    auto right = left;
    right.camera_id = raw ? 1 : 3;
    right.source_camera_id = 1;
    auto geometry = std::make_shared<StereoObservationGeometry>(
        camera, model, model, ImageGeometry(left), ImageGeometry(right));
    factory = std::make_shared<StereoFactorFactory>(camera, geometry, session);
  }
  KeyframeProposal Proposal(LocalMappingBackend& owner) const {
    return Proposal(owner.CurrentToken());
  }
  KeyframeProposal Proposal(const LocalMapToken& source, int seeds = 30) const {
    KeyframeProposal p;
    p.source = source;
    p.frame.id = p.source.reference_frame + 1;
    p.frame.timestamp = p.source.reference_timestamp + 100;
    p.frame.pose.translation = Vector3(1, 0, 0);
    p.demand.requested = true;
    p.exposure_seconds = {.01, .02};
    for (int i = 0; i < seeds; ++i) {
      StereoSeed seed;
      seed.position = Vector3((i % 6 - 3) * .1, (i / 6 - 2) * .1, 5);
      Eigen::Vector2d left, right;
      const auto& rig = factory->geometry()->workingModel()->rig();
      Check(rig.ProjectLeft(seed.position, left) &&
                rig.ProjectRight(seed.position, right),
            "invalid seed fixture");
      seed.measurement = {-1,
                          {float(left.x()), float(left.y())},
                          float(right.x()),
                          float(right.y()),
                          .75f};
      p.seeds.push_back(seed);
    }
    return p;
  }
  void Initialize(LocalMappingBackend& owner) const {
    owner.Process(*owner.Admit(Proposal(owner)).ticket);
  }
};
inline bool SameObservation(const Observation& a, const Observation& b) {
  return a.point == b.point && a.pixel == b.pixel && a.right == b.right &&
         a.right_y == b.right_y && a.weight == b.weight &&
         a.binding == b.binding;
}
inline void SameOrigins(const LandmarkOriginSnapshot& a,
                        const LandmarkOriginSnapshot& b) {
  Check(a.origins.size() == b.origins.size(), "origin count changed");
  for (size_t i = 0; i < a.origins.size(); ++i) {
    const auto& x = a.origins[i];
    const auto& y = b.origins[i];
    Check(x.source == y.source && x.birth_keyframe == y.birth_keyframe &&
              x.point_left == y.point_left &&
              SameObservation(x.measurement, y.measurement),
          "immutable origin changed");
  }
}
inline void Consistent(const LocalMappingBackend& owner, size_t points,
                       size_t frames) {
  const auto map = owner.Read();
  Check(map.points.size() == points && map.frames.size() == frames &&
            owner.LandmarkOrigins().origins.size() == points &&
            owner.ObservationStatistics().stored_frames == frames,
        "partial map/observations/origins installation");
  for (const auto& frame : map.frames) {
    const auto indexed = owner.Observations(frame.id);
    Check(indexed.size() == frame.observations.size(), "index size mismatch");
    for (size_t i = 0; i < indexed.size(); ++i)
      Check(SameObservation(indexed.at(i), frame.observations[i]),
            "index payload mismatch");
  }
}
}  // namespace origins_test
#endif
