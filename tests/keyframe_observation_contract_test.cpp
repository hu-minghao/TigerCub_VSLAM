#include <stdexcept>

#include "extras/vslam_keyframe_localization/observation_contract.h"
#include "extras/vslam_keyframe_localization/stereo_factor_factory.h"
using namespace keyframe;
namespace {
void Check(bool b, const char* m) {
  if (!b) throw std::runtime_error(m);
}
template <class F>
void Reject(F f) {
  bool rejected = false;
  try {
    f();
  } catch (const std::exception&) {
    rejected = true;
  }
  Check(rejected, "invalid accepted");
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
}  // namespace
int main() {
  auto g = Geometry();
  auto s = NewObservationSession();
  ObservationPublisher pub(s, g);
  StereoFrame f;
  f.id = 3;
  f.timestamp = 99;
  f.observations = {{4, {320, 240}, 310, 240}};
  pub.Stamp(f, .01, .02);
  auto b = f.observations[0].binding;
  pub.Stamp(f, .01, .02);
  Check(f.observations[0].binding == b, "stamp not idempotent");
  f.observations[0].point = 7;
  auto d = DescribeObservation(f.observations[0]);
  Check(d.landmark == 7 && d.residual_dimension == 4 &&
            d.measurements.size() == 2,
        "group contract");
  Check(d.measurements[0].timestamp == 99 &&
            d.measurements[1].exposure_seconds == .02,
        "metadata");
  Reject([&] { pub.Stamp(f, .03, .02); });
  StereoFrame next = f;
  next.id++;
  next.timestamp++;
  pub.Stamp(next);
  Check(next.observations[0].binding->track == b->track, "track lost");
  Check(next.observations[0].binding->measurements != b->measurements,
        "measurement reused");
  ObservationPublisher foreign(NewObservationSession(), g);
  Reject([&] { foreign.Stamp(f); });
  f.timestamp++;
  Reject([&] { pub.Stamp(f); });
  auto different_geometry = Geometry();
  ObservationPublisher wrong_geometry(s, different_geometry);
  Reject([&] { wrong_geometry.Stamp(next); });
  StereoFrame added;
  added.id = 99;
  added.observations = {{7, {320, 240}, 310, 240}, {7, {321, 240}, 311, 240}};
  pub.Stamp(added);
  Check(added.observations[0].binding->track !=
            added.observations[1].binding->track,
        "fresh tracks share landmark identity");
  pub.Stamp(added, .01, .02);
  auto known = added.observations[0].binding;
  pub.Stamp(added);
  Check(added.observations[0].binding == known,
        "unknown exposure erased known metadata");
  Check(known->exposure_seconds[0] == .01, "exposure enrichment failed");
  auto bad = f.observations[0];
  bad.right_y = -1;
  StereoFactorFactory factory(g->camera(), g, s);
  Check(!factory.ValidMeasurement(bad), "raw right row invented");
  auto rect = Geometry(false);
  // The legacy Camera must describe the rectified working context.
  for (int field = 0; field < 5; ++field) {
    auto mismatch = rect->camera();
    double* values[] = {&mismatch.fx, &mismatch.fy, &mismatch.cx, &mismatch.cy,
                        &mismatch.baseline};
    *values[field] += field == 4 ? .1 : 200;
    Reject([&] {
      StereoObservationGeometry bad(mismatch, rect->physicalModel(),
                                    rect->workingModel(), rect->left(),
                                    rect->right());
    });
  }
  auto rounded = rect->camera();
  rounded.fx += 1e-10;
  rounded.baseline += 1e-12;
  StereoObservationGeometry accepted(rounded, rect->physicalModel(),
                                     rect->workingModel(), rect->left(),
                                     rect->right());
  Check(accepted.camera().fx == rounded.fx &&
            accepted.camera().baseline == rounded.baseline,
        "legacy Camera was overwritten");
  // Raw model factors do not derive calibration from the legacy Camera.
  StereoObservationGeometry raw_placeholder(
      Camera{}, g->physicalModel(), g->workingModel(), g->left(), g->right());
  Check(raw_placeholder.kind() == StereoFactorKind::kModelPixel,
        "raw placeholder changed factor kind");
  ObservationPublisher rp(NewObservationSession(), rect);
  StereoFrame rf;
  rf.observations = {{0, {320, 240}, 310}};
  rp.Stamp(rf);
  Check(DescribeObservation(rf.observations[0])
                .measurements[1]
                .valid_components == 1,
        "legacy U-only");
  Reject([&] {
    StereoObservationGeometry badg(g->camera(), g->physicalModel(),
                                   g->workingModel(), g->left(), rect->right());
  });
  Reject([&] {
    StereoObservationGeometry badg(g->camera(), g->physicalModel(),
                                   g->workingModel(), g->left(), g->left());
  });
  auto other = std::make_shared<StereoModelContext>(
      Camera{201, 200, 320, 240, .2}, 640, 480);
  Reject([&] {
    StereoObservationGeometry badg(g->camera(), other, g->workingModel(),
                                   g->left(), g->right());
  });
}
