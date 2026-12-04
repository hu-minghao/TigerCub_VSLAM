#include "helpers/async_loop_correction_test_support.h"

namespace {
void TestAppliesProposalToCurrentLiveStateAndPreservesTail() {
  std::vector<StereoFrame> frames;
  std::vector<Landmark> points;
  Relocalizer relocalizer;
  Setup(frames, points, relocalizer);
  StereoMapFusion fusion;
  uint64_t epoch = 5;
  AsyncLoopProposal proposal = MakeProposal(frames);

  // A local BA ran after the worker's graph snapshot.
  frames[2].pose = keyframe::Compose(Pose({-.03, .06, .02}, {1, .3, .2}, -.018),
                                     frames[2].pose);
  frames[4].pose = keyframe::Compose(Pose({.02, -.01, .05}, {.3, 1, -.4}, .014),
                                     frames[4].pose);
  frames[1].pose = keyframe::Compose(Pose({.01, .02, -.01}, {1, -.2, .3}, .009),
                                     frames[1].pose);

  const CameraPose old_live_k0 = frames[0].pose;
  const CameraPose old_live_k2 = frames[2].pose;
  const CameraPose old_live_k4 = frames[4].pose;
  const CameraPose old_ordinary_relative =
      keyframe::Compose(frames[1].pose, keyframe::Inverse(frames[0].pose));
  const CameraPose old_tail_relative =
      keyframe::Compose(frames[4].pose, keyframe::Inverse(frames[2].pose));
  const Vector3 host_camera_before =
      frames[4].pose.Transform(points[2].position);
  const CameraPose delta0 = keyframe::Compose(
      keyframe::Inverse(proposal.before_poses[0]), proposal.after_poses[0]);
  const CameraPose delta2 = keyframe::Compose(
      keyframe::Inverse(proposal.before_poses[1]), proposal.after_poses[1]);
  const CameraPose expected_k0 = keyframe::Compose(old_live_k0, delta0);
  const CameraPose expected_k2 = keyframe::Compose(old_live_k2, delta2);
  const CameraPose expected_k4 = keyframe::Compose(old_live_k4, delta2);
  const CameraPose wrong_order = keyframe::Compose(
      keyframe::Compose(proposal.after_poses[1],
                        keyframe::Inverse(proposal.before_poses[1])),
      old_live_k2);
  Check(!SamePose(expected_k2, wrong_order, 1e-4),
        "Synthetic pose must distinguish noncommuting correction order");

  LoopEvent event;
  event.stage = "unchanged-until-commit";
  AsyncLoopApplyTiming timing;
  std::shared_ptr<const StereoMapFusion> committed_fusion;
  const bool applied = keyframe::ApplyAsyncLoopCorrection(
      proposal, epoch, frames, points, {0, 2, 4}, fusion, relocalizer, event,
      &timing, &committed_fusion);
  Check(applied && epoch == 6, "Valid proposal must apply and advance epoch");
  Check(
      SamePose(frames[0].pose, expected_k0) &&
          SamePose(frames[2].pose, expected_k2) &&
          SamePose(frames[4].pose, expected_k4),
      "Proposal must correct live prefix and propagate its last delta to tail");
  Check(SamePose(keyframe::Compose(frames[1].pose,
                                   keyframe::Inverse(frames[0].pose)),
                 old_ordinary_relative),
        "Ordinary frame must preserve its current anchor-relative pose");
  Check(SamePose(keyframe::Compose(frames[4].pose,
                                   keyframe::Inverse(frames[2].pose)),
                 old_tail_relative),
        "New keyframe tail must preserve its relative motion");
  Check((frames[4].pose.Transform(points[2].position) - host_camera_before)
                .norm() < 1e-9,
        "Landmark host projection must remain invariant");
  Check(fusion.Representative(1) == 0,
        "Verified loop pair must update current live fusion aliases");
  Check(committed_fusion && committed_fusion->Representative(1) == 0,
        "Accepted ACK snapshot must contain the committed fusion state");
  Check(SamePose(keyframe::RelocalizerTestPeer::Pose(relocalizer, 2),
                 frames[4].pose),
        "Relocalizer entries must receive the latest candidate poses");
  Check(event.accepted && event.reference == 0 && event.current == 2 &&
            event.stage == "committed" && event.reason == "accepted",
        "Published event must describe the accepted live correction");
  Check(timing.total_ms >= timing.prepare_ms && timing.publish_ms >= 0,
        "Apply timing must include prepare and publish durations");
  const Snapshot after_commit =
      Capture(frames, points, fusion, relocalizer, event, epoch);
  Check(!keyframe::ApplyAsyncLoopCorrection(proposal, epoch, frames, points,
                                            {0, 2, 4}, fusion, relocalizer,
                                            event),
        "Applying the same proposal after epoch advance must be rejected");
  Check(SameSnapshot(after_commit, frames, points, fusion, relocalizer, event,
                     epoch),
        "Duplicate proposal rejection must preserve the committed state");
}

void TestInvalidAndStaleProposalsLeaveAllStateUnchanged() {
  std::vector<StereoFrame> frames;
  std::vector<Landmark> points;
  Relocalizer relocalizer;
  Setup(frames, points, relocalizer);
  StereoMapFusion fusion;
  uint64_t epoch = 5;
  LoopEvent event;
  event.stage = "preserve-me";
  const auto valid = MakeProposal(frames);

  std::vector<AsyncLoopProposal> invalid;
  auto zero_sequence = valid;
  zero_sequence.sequence = 0;
  invalid.push_back(zero_sequence);
  auto stale = valid;
  stale.base_epoch = 4;
  invalid.push_back(stale);
  auto unusable = valid;
  unusable.solve.usable = false;
  invalid.push_back(unusable);
  auto bad_ids = valid;
  bad_ids.keyframe_ids[1] = 4;
  invalid.push_back(bad_ids);
  auto nonfinite = valid;
  nonfinite.after_poses[1].translation.x() =
      std::numeric_limits<double>::quiet_NaN();
  invalid.push_back(nonfinite);

  for (const auto& proposal : invalid) {
    const Snapshot before =
        Capture(frames, points, fusion, relocalizer, event, epoch);
    Check(!keyframe::ApplyAsyncLoopCorrection(proposal, epoch, frames, points,
                                              {0, 2, 4}, fusion, relocalizer,
                                              event),
          "Invalid proposal must be rejected");
    Check(
        SameSnapshot(before, frames, points, fusion, relocalizer, event, epoch),
        "Rejected proposal must preserve live map, cache, event, and epoch");
  }

  const Snapshot before_bad_cache =
      Capture(frames, points, fusion, relocalizer, event, epoch);
  keyframe::RelocalizerTestPeer::SetLastFrameId(relocalizer, 99);
  const Snapshot with_bad_cache =
      Capture(frames, points, fusion, relocalizer, event, epoch);
  Check(
      !keyframe::ApplyAsyncLoopCorrection(
          valid, epoch, frames, points, {0, 2, 4}, fusion, relocalizer, event),
      "Invalid current relocalizer entries must reject correction");
  Check(SameSnapshot(with_bad_cache, frames, points, fusion, relocalizer, event,
                     epoch),
        "Cache validation failure must preserve active state");
  keyframe::RelocalizerTestPeer::SetLastFrameId(relocalizer, 4);
  Check(SameSnapshot(before_bad_cache, frames, points, fusion, relocalizer,
                     event, epoch),
        "Restoring the original cache ID must restore the captured state");

  const CameraPose world_chart = Pose({.8, -.3, .2}, {.3, 1, .6}, .2);
  for (auto& frame : frames)
    frame.pose = keyframe::Compose(frame.pose, keyframe::Inverse(world_chart));
  for (auto& point : points)
    point.position = world_chart.Transform(point.position);
  const Snapshot transformed =
      Capture(frames, points, fusion, relocalizer, event, epoch);
  Check(
      !keyframe::ApplyAsyncLoopCorrection(
          valid, epoch, frames, points, {0, 2, 4}, fusion, relocalizer, event),
      "A proposal from another global world chart must be rejected");
  Check(SameSnapshot(transformed, frames, points, fusion, relocalizer, event,
                     epoch),
        "Gauge mismatch rejection must preserve the transformed live state");
}

void TestFastPathCorrectionMatchesLegacy() {
  Snapshot expected;
  auto run = [&](bool fast, bool targeted, auto&& verify) {
    std::vector<StereoFrame> frames;
    std::vector<Landmark> points;
    Relocalizer relocalizer;
    Setup(frames, points, relocalizer);
    StereoMapFusion fusion;
    uint64_t epoch = 5;
    LoopEvent event;
    const AsyncLoopProposal proposal = MakeProposal(frames);
    Check(keyframe::ApplyAsyncLoopCorrection(
              proposal, epoch, frames, points, {0, 2, 4}, fusion, relocalizer,
              event, nullptr, nullptr, {}, fast, targeted),
          "Correction must apply");
    verify(frames, points, fusion, relocalizer, event, epoch);
  };
  run(false, false,
      [&](const auto& frames, const auto& points, const auto& fusion,
          const auto& relocalizer, const auto& event, uint64_t epoch) {
        expected = Capture(frames, points, fusion, relocalizer, event, epoch);
      });
  for (const bool targeted : {false, true}) {
    run(true, targeted,
        [&](const auto& frames, const auto& points, const auto& fusion,
            const auto& relocalizer, const auto& event, uint64_t epoch) {
          Check(SameSnapshot(expected, frames, points, fusion, relocalizer,
                             event, epoch),
                "Fast-path correction must match legacy state exactly");
        });
  }
}

}  // namespace

int main() {
  try {
    TestAppliesProposalToCurrentLiveStateAndPreservesTail();
    TestInvalidAndStaleProposalsLeaveAllStateUnchanged();
    TestFastPathCorrectionMatchesLegacy();
    std::cout << "Async loop correction tests passed\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
