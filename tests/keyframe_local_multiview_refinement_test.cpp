#include <iostream>

#include "extras/vslam_keyframe_localization/local_multiview_refinement.h"
#include "keyframe_landmark_origins_fixture.h"

namespace {
using namespace keyframe;
using origins_test::Check;

void Refine(bool raw, bool degenerate) {
  origins_test::Fixture fixture(raw);
  LocalMappingBackend owner(fixture.camera, fixture.config, fixture.session,
                            fixture.factory);
  const Vector3 truth(.2, -.1, 4);
  std::vector<StereoFrame> frames(3);
  for (int i = 0; i < 3; ++i) {
    auto& frame = frames[i];
    frame.id = i;
    frame.anchor = i;
    frame.timestamp = i + 100;
    frame.keyframe = i != 1;
    if (i == 1) frame.anchor = 0;
    frame.pose.translation.x() = degenerate ? 0 : -.2 * i;
    const auto local = frame.pose.Transform(truth);
    Eigen::Vector2d pixel;
    const auto& rig = fixture.factory->geometry()->workingModel()->rig();
    Check(rig.ProjectLeft(local, pixel), "invalid synthetic left ray");
    frame.observations.push_back(
        {0, {float(pixel.x()), float(pixel.y())}, -1, -1});
  }
  const Vector3 initial = truth + Vector3(.015, -.008, .045);
  owner.Import(frames, {{initial}}, {0, 2});
  const auto token = owner.CurrentToken();
  const auto old = owner.Observations(0);
  const auto origins = owner.LandmarkOrigins();
  const auto result = owner.RefineLocalLandmarks(token, 0);
  Check(result.candidates == 1 && result.candidate_frames == 1 &&
            result.observation_scans <= 24000 &&
            result.refined == (degenerate ? 0u : 1u),
        "refinement did not distinguish useful and degenerate multiview");
  const auto current = owner.CurrentToken();
  const auto map = owner.Read();
  Check(map.points.size() == 1 &&
            (degenerate ? map.points[0].position == initial
                        : (map.points[0].position - truth).norm() < 1e-4),
        "fixed-pose refit failed to recover the known point");
  Check(
      owner.Observers(0) == std::vector<int>({0, 1, 2}) &&
          owner.Observations(0).info().revision == old.info().revision &&
          origins_test::SameObservation(owner.Observations(0).at(0), old.at(0)),
      "point-only refit changed observation posts or bindings");
  origins_test::SameOrigins(origins, owner.LandmarkOrigins());
  for (int i = 0; i < 3; ++i)
    Check(map.frames[i].pose.translation == frames[i].pose.translation,
          "point-only refit changed camera pose");
  Check(
      current.geometry_generation == token.geometry_generation + result.refined,
      "refit did not update geometry exactly once");
  if (!degenerate) {
    origins_test::Reject([&] { owner.RefineLocalLandmarks(token, 0); });
    Check(owner.RefineLocalLandmarks(current, 0).refined == 0 &&
              owner.CurrentToken().revision == current.revision,
          "converged landmark should be a no-op");
  }
}
void ReusesObserverFrames() {
  origins_test::Fixture fixture;
  LocalMappingBackend owner(fixture.camera, fixture.config, fixture.session,
                            fixture.factory);
  std::vector<StereoFrame> frames(3);
  std::vector<Landmark> points;
  const auto& rig = fixture.factory->geometry()->workingModel()->rig();
  for (int i = 0; i < 3; ++i) {
    frames[i].id = frames[i].anchor = i;
    frames[i].timestamp = 100 + i;
    frames[i].keyframe = true;
    frames[i].pose.translation.x() = -.25 * i;
  }
  for (int id = 0; id < 36; ++id) {
    const Vector3 truth(.03 * id, .12, 4);
    points.push_back({truth + Vector3(.015, 0, .045)});
    for (auto& frame : frames) {
      Eigen::Vector2d pixel;
      Check(rig.ProjectLeft(frame.pose.Transform(truth), pixel),
            "invalid budget fixture pixel");
      frame.observations.push_back(
          {id, {float(pixel.x()), float(pixel.y())}, -1, -1});
    }
  }
  owner.Import(std::move(frames), std::move(points), {0, 1, 2});
  auto result = owner.RefineLocalLandmarks(owner.CurrentToken(), 0);
  Check(result.refined == 32 && result.next_cursor == 32 &&
            result.observation_scans == 108 && result.budget_exhausted,
        "the same observation frame was rescanned per point");
  result = owner.RefineLocalLandmarks(owner.CurrentToken(), result.next_cursor);
  Check(result.refined == 4 && result.observation_scans == 108,
        "cursor did not cover the remaining points");
}
}  // namespace

int main() {
  try {
    Refine(false, false);
    Refine(true, false);
    Refine(false, true);
    Refine(true, true);
    ReusesObserverFrames();
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
