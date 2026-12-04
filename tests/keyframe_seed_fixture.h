#ifndef VSLAM_TESTS_KEYFRAME_SEED_FIXTURE_H_
#define VSLAM_TESTS_KEYFRAME_SEED_FIXTURE_H_

#include <stdexcept>

#include "extras/vslam_keyframe_localization/local_mapping_backend.h"

namespace keyframe_test {
inline std::shared_ptr<const keyframe::StereoFactorFactory> SeedFactory(
    keyframe::Camera camera,
    std::shared_ptr<const keyframe::StereoModelContext> raw_context = {}) {
  using namespace keyframe;
  const bool raw = bool(raw_context);
  auto model =
      raw ? std::move(raw_context)
          : std::make_shared<const StereoModelContext>(camera, 640, 480);
  ImageGeometrySpec left;
  left.camera_id = raw ? 0 : 2;
  left.source_camera_id = 0;
  left.domain = raw ? MeasurementDomain::kRawSensorPixel
                    : MeasurementDomain::kRectifiedPixel;
  left.source_model = left.working_model =
      MakeCameraModel(model->rig().left().calibration());
  left.calibration_version = left.working_calibration_version =
      model->fingerprint();
  left.processing_version = "seed-test";
  auto right = left;
  right.camera_id = raw ? 1 : 3;
  right.source_camera_id = 1;
  right.source_model = right.working_model =
      MakeCameraModel(model->rig().right().calibration());
  auto geometry = std::make_shared<const StereoObservationGeometry>(
      camera, model, model, ImageGeometry(left), ImageGeometry(right));
  return std::make_shared<const StereoFactorFactory>(camera, geometry,
                                                     NewObservationSession());
}

inline const keyframe::StereoFrame& PromoteSeeds(
    keyframe::LocalMappingBackend& owner, keyframe::StereoFrame frame,
    std::vector<keyframe::StereoSeed> seeds) {
  keyframe::KeyframeProposal proposal;
  proposal.frame = std::move(frame);
  proposal.seeds = std::move(seeds);
  proposal.source = owner.CurrentToken();
  proposal.demand.requested = true;
  const auto admission = owner.Admit(std::move(proposal));
  if (!admission.ticket)
    throw std::runtime_error("Seed fixture was not admitted: " +
                             admission.reason);
  return owner.Process(*admission.ticket);
}

inline void InitializeFromSeeds(
    keyframe::Camera camera,
    const std::shared_ptr<const keyframe::StereoFactorFactory>& factory,
    const keyframe::StereoFrontend& frontend,
    const keyframe::StereoImages& images, keyframe::StereoFrame& frame,
    std::vector<keyframe::Landmark>& points, int target) {
  keyframe::LocalMappingBackend owner(camera, {}, factory->session(), factory);
  frame =
      PromoteSeeds(owner, frame, frontend.PrepareSeeds(images, frame, target));
  points = owner.Read().points;
}
}  // namespace keyframe_test

#endif  // VSLAM_TESTS_KEYFRAME_SEED_FIXTURE_H_
