#include <iostream>

#include "extras/vslam_keyframe_localization/cross_keyframe_landmarks.h"
#include "extras/vslam_keyframe_localization/local_map_snapshot.h"
#include "keyframe_landmark_origins_fixture.h"

namespace {
using namespace origins_test;
void AtomicBirth(bool raw) {
  Fixture fixture(raw);
  LocalMappingBackend owner(fixture.camera, fixture.config, fixture.session,
                            fixture.factory);
  fixture.Initialize(owner);
  auto current = fixture.Proposal(owner);
  current.frame.pose.translation.x() -= .5;
  current.exposure_seconds = {.02, .03};
  owner.Process(*owner.Admit(std::move(current)).ticket);
  Consistent(owner, 60, 2);
  const auto token = owner.CurrentToken();
  const auto old_host = owner.Observations(0);
  const auto old_current = owner.Observations(1);
  const auto& rig = fixture.factory->geometry()->workingModel()->rig();
  const Vector3 truth(.45, -.8, 3);
  Eigen::Vector2d a, b;
  Check(rig.ProjectLeft(owner.Read().frames[0].pose.Transform(truth), a) &&
            rig.ProjectLeft(owner.Read().frames[1].pose.Transform(truth), b),
        "invalid image point in cross-keyframe fixture");
  const CrossKeyframeMatch match{
      0, {float(a.x()), float(a.y())}, {float(b.x()), float(b.y())}};
  auto conflict = match;
  conflict.host_pixel = old_host.at(0).pixel;
  const auto count =
      owner.CommitCrossKeyframeLandmarks(token, {conflict, match, match});
  Check(count == 1, "duplicate or conflicting cross-keyframe birth");
  Consistent(owner, 61, 2);
  const auto& point = owner.Read().points.back().position;
  Check((point - truth).norm() < 1e-4, "inaccurate cross-keyframe point");
  Check(owner.Observers(60) == std::vector<int>({0, 1}) &&
            owner.KeyframeSupport(60) == 2 &&
            owner.PointState(60) == LandmarkState::kConfirmed &&
            owner.CurrentToken().geometry_generation ==
                token.geometry_generation + 1 &&
            old_host.size() == 30 && old_current.size() == 30,
        "index or generation inconsistent with atomic birth");
  const auto x = owner.Observations(0).at(30);
  const auto y = owner.Observations(1).at(30);
  Check(x.right < 0 && y.right < 0 && x.binding->track == y.binding->track &&
            x.binding->group != y.binding->group &&
            x.binding->measurements[0] != y.binding->measurements[0] &&
            x.binding->exposure_seconds[0] == .01 &&
            y.binding->exposure_seconds[0] == .02,
        "cross-frame measurements lost track, independent IDs or exposure");
  const auto origins = owner.LandmarkOrigins();
  const auto& origin = origins.origins[60];
  Check(origin.source == LandmarkSource::kCrossKeyframe &&
            origin.birth_keyframe == 1 && origin.cross_keyframe &&
            origin.cross_keyframe->host_keyframe == 0 &&
            SameObservation(origin.cross_keyframe->host_measurement, x) &&
            SameObservation(origin.measurement, y) &&
            origin.cross_keyframe->relative_sigma > 0 &&
            origin.cross_keyframe->parallax_radians > 0,
        "two-view origin missing");
  Reject([&] { owner.CommitCrossKeyframeLandmarks(token, {match}); });
  const auto fresh = owner.CurrentToken();
  Check(owner.CommitCrossKeyframeLandmarks(fresh, {match}) == 0 &&
            owner.CurrentToken().revision == fresh.revision,
        "repeat attachment unexpectedly changed the map");
  const auto snapshot =
      owner.CaptureSnapshot({}, fixture.config.tracking_budget);
  Check(snapshot->FindPoint(60) != nullptr, "new point missing in snapshot");
}
void SupplementalAssociation(bool raw) {
  Fixture fixture(raw);
  LocalMappingBackend owner(fixture.camera, fixture.config, fixture.session,
                            fixture.factory);
  fixture.Initialize(owner);
  fixture.Initialize(owner);
  auto current = fixture.Proposal(owner);
  current.frame.pose.translation.x() -= .5;
  current.exposure_seconds = {.02, .03};
  owner.Process(*owner.Admit(std::move(current)).ticket);

  const auto token = owner.CurrentToken();
  const auto host = owner.Observations(0);
  const auto before = owner.Observations(2);
  const auto& rig = fixture.factory->geometry()->workingModel()->rig();
  Eigen::Vector2d pixel;
  Check(rig.ProjectLeft(owner.Read().frames[2].pose.Transform(
                            owner.Read().points[0].position),
                        pixel),
        "invalid supplemental projection fixture");
  const CrossKeyframeLink link{0, 0, {float(pixel.x()), float(pixel.y())}};
  const CrossKeyframeLink conflict{0, 0, before.at(0).pixel};
  const CrossKeyframeLink no_host{0, 30, link.current_pixel};
  CrossKeyframeLink inconsistent = link;
  inconsistent.current_pixel.y += 8;
  Check(owner.CommitCrossKeyframeLinks(
            token, {conflict, no_host, inconsistent, link, link}) == 1,
        "supplemental links accepted a conflict or lost a valid inlier");
  Consistent(owner, 90, 3);
  const auto added = owner.Observations(2).at(30);
  Check(owner.Observers(0) == std::vector<int>({0, 2}) &&
            owner.PointState(0) == LandmarkState::kConfirmed &&
            owner.CurrentToken().geometry_generation ==
                token.geometry_generation + 1 &&
            host.size() == 30 && before.size() == 30 &&
            owner.Observations(0).size() == 30 &&
            owner.ObservationStatistics().last_updated_frames == 1 &&
            added.right < 0 && added.right_y < 0 &&
            added.pixel == link.current_pixel &&
            added.binding->track == host.at(0).binding->track &&
            added.binding->group != host.at(0).binding->group &&
            added.binding->exposure_seconds[0] == .02,
        "supplemental link lost binding, index, or generation semantics");
  Reject([&] { owner.CommitCrossKeyframeLinks(token, {link}); });
  const auto fresh = owner.CurrentToken();
  Check(owner.CommitCrossKeyframeLinks(fresh, {link}) == 0 &&
            owner.CurrentToken().revision == fresh.revision,
        "repeat link unexpectedly changed the map");
}
}  // namespace
int main() {
  try {
    AtomicBirth(false);
    AtomicBirth(true);
    SupplementalAssociation(false);
    SupplementalAssociation(true);
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
