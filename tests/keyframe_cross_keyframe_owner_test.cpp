#include <iostream>

#include "keyframe_landmark_origins_fixture.h"
#include "tiger_vslam/cross_keyframe_landmarks.h"
#include "tiger_vslam/local_map_snapshot.h"

namespace {
using namespace origins_test;
void DelayedRelocalizerIndex() {
  Relocalizer index;
  const cv::Mat image(240, 320, CV_8U, cv::Scalar(90));
  StereoFrame first, second;
  first.observations = {{0, {100, 100}}};
  second.id = 1;
  second.observations = {{1, {110, 110}}};
  index.Remember(image, first);
  index.Remember(image, second);
  first.observations = {{2, {120, 120}}};
  index.Remember(image, first, true);
  const auto entries = index.ExportEntries();
  Check(entries.size() == 2 && entries[0].frame_id == 0 &&
            entries[0].point_ids == std::vector<int>({0, 2}) &&
            entries[0].descriptors.rows == 2 && entries[1].frame_id == 1,
        "delayed birth did not extend the original relocalization entry");
}
void PreferReliableStereo(bool raw) {
  Fixture fixture(raw);
  fixture.config.cross_keyframe_landmarks = true;
  LocalMappingBackend owner(fixture.camera, fixture.config, fixture.session,
                            fixture.factory);
  fixture.Initialize(owner);
  auto proposed = fixture.Proposal(owner);
  const auto& rig = fixture.factory->geometry()->workingModel()->rig();
  const Vector3 far(4, -2, 45);
  Eigen::Vector2d left, right;
  Check(rig.ProjectLeft(far, left) && rig.ProjectRight(far, right),
        "invalid far stereo seed fixture");
  proposed.seeds.push_back({{-1,
                             {float(left.x()), float(left.y())},
                             float(right.x()),
                             float(right.y())},
                            far});
  owner.Process(*owner.Admit(std::move(proposed)).ticket);
  Consistent(owner, 60, 2);
  Check(owner.DeferredStereoPixels() ==
            std::vector<cv::Point2f>{{float(left.x()), float(left.y())}},
        "weak stereo observation unavailable for temporal matching");

  auto recovery = fixture.Proposal(owner);
  const auto& old = owner.Read().frames.back().observations;
  recovery.frame.observations.assign(old.begin(), old.begin() + 25);
  recovery.seeds.assign(5, {{-1,
                             {float(left.x()), float(left.y())},
                             float(right.x()),
                             float(right.y())},
                            far});
  const auto& recovered =
      owner.Process(*owner.Admit(std::move(recovery)).ticket);
  Check(recovered.keyframe && recovered.observations.size() == 25 &&
            owner.Read().points.size() == 60,
        "weak stereo vetoed a recovery keyframe or entered the map");
}
void AtomicBirth(bool raw) {
  Fixture fixture(raw);
  LocalMappingBackend owner(fixture.camera, fixture.config, fixture.session,
                            fixture.factory);
  fixture.Initialize(owner);
  auto intermediate = fixture.Proposal(owner);
  intermediate.frame.pose.translation.x() -= .25;
  intermediate.exposure_seconds = {.015, .025};
  owner.Process(*owner.Admit(std::move(intermediate)).ticket);
  auto current = fixture.Proposal(owner);
  current.frame.pose.translation.x() -= .5;
  current.exposure_seconds = {.02, .03};
  owner.Process(*owner.Admit(std::move(current)).ticket);
  Consistent(owner, 90, 3);
  const auto token = owner.CurrentToken();
  const auto old_host = owner.Observations(0);
  const auto old_support = owner.Observations(1);
  const auto old_current = owner.Observations(2);
  const auto& rig = fixture.factory->geometry()->workingModel()->rig();
  const Vector3 truth(.45, -.8, 3);
  Eigen::Vector2d a, b, c;
  Check(rig.ProjectLeft(owner.Read().frames[0].pose.Transform(truth), a) &&
            rig.ProjectLeft(owner.Read().frames[1].pose.Transform(truth), b) &&
            rig.ProjectLeft(owner.Read().frames[2].pose.Transform(truth), c),
        "invalid image point in cross-keyframe fixture");
  const CrossKeyframeMatch match{0,
                                 {float(a.x()), float(a.y())},
                                 {float(c.x()), float(c.y())},
                                 1,
                                 {float(b.x()), float(b.y())}};
  auto conflict = match;
  conflict.host_pixel = old_host.at(0).pixel;
  auto unsupported = match;
  unsupported.support_frame = -1;
  auto bad_support = match;
  bad_support.support_pixel.y += 8;
  Check(owner.CommitCrossKeyframeLandmarks(token, {unsupported, bad_support}) ==
                0 &&
            owner.CurrentToken().revision == token.revision,
        "missing or inconsistent support modified the map");
  const auto count =
      owner.CommitCrossKeyframeLandmarks(token, {conflict, match, match});
  Check(count == 1, "duplicate or conflicting cross-keyframe birth");
  Consistent(owner, 91, 3);
  const auto& point = owner.Read().points.back().position;
  Check((point - truth).norm() < 1e-4, "inaccurate cross-keyframe point");
  Check(owner.Observers(90) == std::vector<int>({0, 1, 2}) &&
            owner.KeyframeSupport(90) == 3 &&
            owner.PointState(90) == LandmarkState::kConfirmed &&
            owner.CurrentToken().geometry_generation ==
                token.geometry_generation + 1 &&
            old_host.size() == 30 && old_support.size() == 30 &&
            old_current.size() == 30,
        "index or generation inconsistent with atomic birth");
  const auto x = owner.Observations(0).at(30);
  const auto y = owner.Observations(1).at(30);
  const auto z = owner.Observations(2).at(30);
  Check(x.right < 0 && y.right < 0 && z.right < 0 &&
            x.binding->track == y.binding->track &&
            y.binding->track == z.binding->track &&
            x.binding->group != y.binding->group &&
            x.binding->measurements[0] != y.binding->measurements[0] &&
            x.binding->exposure_seconds[0] == .01 &&
            y.binding->measurements[0] != z.binding->measurements[0] &&
            y.binding->exposure_seconds[0] == .015 &&
            z.binding->exposure_seconds[0] == .02,
        "cross-frame measurements lost track, independent IDs or exposure");
  const auto origins = owner.LandmarkOrigins();
  const auto& origin = origins.origins[90];
  Check(origin.source == LandmarkSource::kCrossKeyframe &&
            origin.birth_keyframe == 2 && origin.cross_keyframe &&
            origin.cross_keyframe->host_keyframe == 0 &&
            origin.cross_keyframe->support_keyframe == 1 &&
            SameObservation(origin.cross_keyframe->host_measurement, x) &&
            SameObservation(origin.cross_keyframe->support_measurement, y) &&
            SameObservation(origin.measurement, z) &&
            origin.cross_keyframe->relative_sigma > 0 &&
            origin.cross_keyframe->parallax_radians > 0,
        "three-view origin missing");
  Reject([&] { owner.CommitCrossKeyframeLandmarks(token, {match}); });
  const auto fresh = owner.CurrentToken();
  Check(owner.CommitCrossKeyframeLandmarks(fresh, {match}) == 0 &&
            owner.CurrentToken().revision == fresh.revision,
        "repeat attachment unexpectedly changed the map");
  const auto snapshot =
      owner.CaptureSnapshot({}, fixture.config.tracking_budget);
  Check(snapshot->FindPoint(90) != nullptr, "new point missing in snapshot");
  const auto observation = [&](int id, const Vector3& position) {
    Eigen::Vector2d pixel;
    Check(rig.ProjectLeft(owner.Read().frames[id].pose.Transform(position),
                          pixel),
          "invalid budget fixture point");
    return cv::Point2f(float(pixel.x()), float(pixel.y()));
  };
  std::vector<CrossKeyframeMatch> more;
  for (int i = 0; i < 8; ++i) {
    const Vector3 position(-.75 + i * .22, -1.18, 3.);
    more.push_back({0, observation(0, position), observation(2, position), 1,
                    observation(1, position)});
  }
  auto ordinary = fixture.Proposal(owner).frame;
  owner.CommitOrdinary(std::move(ordinary), fresh);
  const auto latest = owner.CurrentToken();
  Reject([&] { owner.CommitCrossKeyframeLandmarks(fresh, more, 2); });
  Check(owner.CommitCrossKeyframeLandmarks(latest, more, 2) == 7 &&
            owner.Observations(3).size() == 0 &&
            owner.CurrentToken().reference_frame == 3,
        "multiple batches exceeded the per-keyframe birth budget");
  Consistent(owner, 98, 4);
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
    DelayedRelocalizerIndex();
    PreferReliableStereo(false);
    PreferReliableStereo(true);
    AtomicBirth(false);
    AtomicBirth(true);
    SupplementalAssociation(false);
    SupplementalAssociation(true);
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
