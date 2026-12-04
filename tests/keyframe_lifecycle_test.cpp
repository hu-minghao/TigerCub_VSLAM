#include "extras/vslam_keyframe_localization/keyframe_lifecycle.h"

#include <iostream>

#include "extras/vslam_keyframe_localization/local_mapping_backend.h"
#include "keyframe_backend_load_fixture.h"

namespace {
using namespace keyframe;
void Evaluate(const std::filesystem::path& output) {
  backend_load_test::Fixture fixture;
  StereoConfig config;
  config.keyframe_lifecycle_evaluation = true;
  LocalMappingBackend backend(fixture.camera, config, fixture.session,
                              fixture.factory);
  backend.Import(fixture.frames, fixture.points, fixture.keys);
  KeyframeLifecycleEvaluator evaluator(output, 0, 0, 2000, 64, 8, 0);
  const auto candidate = evaluator.Evaluate(backend, 2);
  if (!candidate || candidate->candidate != 1 ||
      candidate->status != KeyframeLifecycleStatus::kEvaluated ||
      candidate->shared_points == 0 || candidate->redundant_points == 0 ||
      candidate->exclusive_points != 0 || !candidate->baseline_valid)
    throw std::runtime_error("duplicate keyframe evidence was not accepted");
  if (evaluator.statistics().rows != 2 ||
      evaluator.statistics().evaluated != 1 ||
      evaluator.statistics().protected_candidates != 1)
    throw std::runtime_error("lifecycle statistics lost rows");
  std::ifstream csv(output / "keyframe_lifecycle.csv");
  std::string initial_row, evaluated_row;
  if (!std::getline(csv, initial_row) || !std::getline(csv, initial_row) ||
      !std::getline(csv, evaluated_row) ||
      initial_row.find("initial") == std::string::npos ||
      evaluated_row.find("evaluated") == std::string::npos)
    throw std::runtime_error("lifecycle CSV missing evidence");

  KeyframeLifecycleEvaluator capped(output / "capped", 0, 0, 1, 64, 8, 0);
  const auto insufficient = capped.Evaluate(backend, 2);
  if (!insufficient ||
      insufficient->status != KeyframeLifecycleStatus::kInsufficient ||
      !insufficient->truncated)
    throw std::runtime_error("observation scan cap was not insufficient");

  KeyframeLifecycleEvaluator no_baseline(output / "baseline", 0, 0, 2000, 64, 8,
                                         100);
  const auto weak = no_baseline.Evaluate(backend, 2);
  if (!weak || weak->status != KeyframeLifecycleStatus::kProtected ||
      weak->protection != KeyframeProtection::kNoValidBaseline)
    throw std::runtime_error("invalid baseline was not protected");

  auto coincident = fixture.frames;
  coincident[2].pose = coincident[0].pose;
  LocalMappingBackend collapsed(fixture.camera, config, fixture.session,
                                fixture.factory);
  collapsed.Import(coincident, fixture.points, fixture.keys);
  KeyframeLifecycleEvaluator collapsed_eval(output / "collapsed", 0, 0, 2000,
                                            64, 8, .001);
  const auto lost_baseline = collapsed_eval.Evaluate(collapsed, 2);
  if (!lost_baseline ||
      lost_baseline->protection != KeyframeProtection::kNoValidBaseline)
    throw std::runtime_error(
        "coincident retained centers incorrectly replaced baseline");

  auto anchored = fixture.frames;
  anchored[2].keyframe = false;
  anchored[2].anchor = 1;
  auto current = anchored[2];
  current.id = 3;
  current.timestamp = 200;
  current.keyframe = true;
  current.anchor = 3;
  anchored.push_back(current);
  LocalMappingBackend anchor_backend(fixture.camera, config, fixture.session,
                                     fixture.factory);
  anchor_backend.Import(anchored, fixture.points, {0, 1, 3});
  KeyframeLifecycleEvaluator anchor_eval(output / "anchor", 0, 0, 2000, 64, 8,
                                         0);
  if (anchor_eval.Evaluate(anchor_backend, 3))
    throw std::runtime_error("anchor-protected candidate was returned");
  if (anchor_eval.statistics().protected_candidates != 2)
    throw std::runtime_error("anchor protection was not recorded");
  KeyframeLifecycleEvaluator archive_anchor(output / "archive_anchor", 0, 0,
                                            2000, 64, 8, 0, true);
  const auto archive_candidate = archive_anchor.Evaluate(anchor_backend, 3);
  if (!archive_candidate ||
      archive_candidate->status != KeyframeLifecycleStatus::kEvaluated ||
      archive_candidate->anchor_references == 0)
    throw std::runtime_error("archive-only anchor blocked logical retirement");
  anchor_backend.RetireTrackingKeyframe(archive_candidate->candidate);
  if (!anchor_backend.TrackingKeyframeRetired(archive_candidate->candidate) ||
      anchor_backend.RetiredTrackingKeyframes() != 1)
    throw std::runtime_error("tracking logical retirement was not recorded");
  config.reclaim_retired_payloads = true;
  config.ba_window = 2;
  config.local_ba_budget.fixed_frames = 0;
  const auto directory = output / "observations";

  LocalMappingBackend recent(fixture.camera, config, fixture.session,
                             fixture.factory);
  recent.Import(fixture.frames, fixture.points, fixture.keys);
  recent.RetireTrackingKeyframe(1);
  recent.RetireLocalBaKeyframe(1);
  if (recent.ReclaimRetiredKeyframePayloads(directory, {}) != 0 ||
      recent.Read().frames[1].observations.empty())
    throw std::runtime_error("active BA keyframe was reclaimed");

  auto anchor_guard_frames = anchored;
  auto fifth = anchor_guard_frames.back();
  fifth.id = 4;
  fifth.timestamp = 300;
  fifth.anchor = 4;
  anchor_guard_frames.push_back(fifth);
  LocalMappingBackend anchor_guard(fixture.camera, config, fixture.session,
                                   fixture.factory);
  anchor_guard.Import(anchor_guard_frames, fixture.points, {0, 1, 3, 4});
  anchor_guard.RetireTrackingKeyframe(1);
  anchor_guard.RetireLocalBaKeyframe(1);
  if (anchor_guard.ReclaimRetiredKeyframePayloads(directory, {}) != 0 ||
      anchor_guard.Read().frames[1].observations.empty())
    throw std::runtime_error("ordinary-frame anchor was reclaimed");

  LocalMappingBackend reclaim_backend(fixture.camera, config, fixture.session,
                                      fixture.factory);
  anchored[2].keyframe = true;
  anchored[2].anchor = 2;
  reclaim_backend.Import(anchored, fixture.points, {0, 1, 2, 3});
  reclaim_backend.RetireTrackingKeyframe(1);
  if (reclaim_backend.ReclaimRetiredKeyframePayloads(directory, {}) != 0)
    throw std::runtime_error(
        "tracking retirement incorrectly released BA payload");
  reclaim_backend.RetireLocalBaKeyframe(1);
  if (reclaim_backend.ReclaimRetiredKeyframePayloads(directory, {1}) != 0)
    throw std::runtime_error("explicit tracking host was reclaimed");

  const auto retained_before = reclaim_backend.Read().frames[1].observations;
  const auto invalid_directory = output / "keyframe_lifecycle.csv";
  if (reclaim_backend.ReclaimRetiredKeyframePayloads(invalid_directory, {}) !=
          0 ||
      reclaim_backend.Read().frames[1].observations.size() !=
          retained_before.size())
    throw std::runtime_error("failed archive modified live observations");

  size_t released_bytes = 0;
  const auto reclaimed = reclaim_backend.ReclaimRetiredKeyframePayloads(
      directory, {}, &released_bytes);
  const auto restored =
      reclaim_backend.ReadArchivedKeyframeObservations(directory, 1);
  if (reclaimed != retained_before.size() ||
      restored.size() != retained_before.size() ||
      released_bytes < reclaimed * sizeof(Observation) ||
      reclaim_backend.Observations(1).size() != 0 ||
      reclaim_backend.Read().frames[1].observations.capacity() != 0 ||
      reclaim_backend.Read().frames[1].id != 1 ||
      reclaim_backend.Read().frames[1].pose.translation !=
          anchored[1].pose.translation)
    throw std::runtime_error("retired payload was not durably reclaimed");
  for (size_t i = 0; i < restored.size(); ++i) {
    const auto& a = restored[i];
    const auto& b = retained_before[i];
    if (a.point != b.point || a.pixel != b.pixel || a.right != b.right ||
        a.right_y != b.right_y || a.weight != b.weight ||
        a.binding->group != b.binding->group ||
        a.binding->track != b.binding->track ||
        a.binding->measurements != b.binding->measurements ||
        a.binding->exposure_seconds != b.binding->exposure_seconds ||
        a.binding->session != b.binding->session ||
        a.binding->frame != b.binding->frame ||
        a.binding->timestamp != b.binding->timestamp)
      throw std::runtime_error(
          "archived measurement or binding identity changed");
  }
}
}  // namespace

int main(int argc, char** argv) {
  try {
    if (argc != 2) throw std::runtime_error("output directory required");
    Evaluate(argv[1]);
    std::cout << "Keyframe lifecycle evaluation passed\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
