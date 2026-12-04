#include <algorithm>
#include <iostream>
#include <map>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "extras/vslam_keyframe_localization/canonical_observations.h"
#include "extras/vslam_keyframe_localization/indexed_fusion.h"
#include "extras/vslam_keyframe_localization/stereo_map_fusion.h"

namespace {
using namespace keyframe;

void Check(bool condition, const std::string& message) {
  if (!condition) throw std::runtime_error(message);
}

Observation Obs(int point, float x, float right = 10, float right_y = 11,
                float weight = 1) {
  Observation value;
  value.point = point;
  value.pixel = {x, x + 1};
  value.right = right;
  value.right_y = right_y;
  value.weight = weight;
  return value;
}

ObservationFrameInfo Info(int id, bool keyframe, uint64_t seq,
                          uint64_t revision) {
  return {7, id, keyframe, seq, revision};
}

FrozenObservationFrame Frame(int id, bool keyframe, uint64_t seq,
                             uint64_t revision,
                             std::vector<Observation> observations) {
  return FrozenObservationFrame(Info(id, keyframe, seq, revision),
                                std::move(observations));
}

bool SameObservation(const Observation& left, const Observation& right) {
  return left.point == right.point && left.pixel == right.pixel &&
         left.right == right.right && left.right_y == right.right_y &&
         left.weight == right.weight;
}

void CheckRange(const CanonicalObservationRange& actual,
                const std::vector<Observation>& expected,
                const std::string& message) {
  Check(actual.size() == expected.size(), message + ": size");
  for (size_t i = 0; i < expected.size(); ++i)
    Check(SameObservation(actual.at(i), expected[i]), message + ": payload");
}

void TestRealStoreBindingMatchesLegacyOracle() {
  ObservationArchiveBuilder root_builder(7);
  root_builder.PutFrame(Frame(5, true, 4, 1, {Obs(11, 200)}));
  root_builder.PutFrame(Frame(10, false, 4, 1,
                              {Obs(7, 10), Obs(9, 10), Obs(8, 20), Obs(10, 20),
                               Obs(16, 150), Obs(16, 151)}));
  root_builder.PutFrame(Frame(30, true, 4, 1, {Obs(14, 40)}));
  const auto root = root_builder.Freeze(4);
  ObservationOverlay overlay(7);
  overlay.PutFrame(Frame(100, false, 9, 1, {Obs(12, 20), Obs(13, 20)}));
  overlay.PutFrame(Frame(5, true, 5, 2, {Obs(11, 200)}));

  const auto aliases = MakeIdentityAliases({7, 0});
  const auto prior_lookup =
      MakeIndexedFusionObservationLookup(ObservationReadView(root, &overlay));
  const auto prior_target = Info(5, true, 5, 2);
  const auto prior = PrepareIndexedFusion(
      aliases, 5, prior_target, {Obs(11, 200)}, 32, {Obs(7, 90)}, prior_lookup);
  Check(prior->DecisionAt(0).kind == IndexedFusionDecisionKind::kAdded,
        "prior operation must create an add-only ACK before this proposal");
  std::vector<Observation> prior_payload;
  for (size_t i = 0; i < prior->target_size(); ++i)
    prior_payload.push_back(prior->TargetAt(i));
  overlay.PutFrame(Frame(5, true, 5, 3, prior_payload));
  const auto accepted_base = MaterializeIndexedFusionAliases(*prior);

  const std::vector<Observation> staged = {Obs(9, 0), Obs(10, 10), Obs(13, 20),
                                           Obs(15, 90)};
  const std::vector<Observation> matches = {Obs(7, 0), Obs(8, 10), Obs(12, 20),
                                            Obs(7, 90)};
  overlay.PutFrame(Frame(30, true, 9, 2, staged));
  const ObservationReadView raw(root, &overlay);
  const auto lookup = MakeIndexedFusionObservationLookup(raw);
  Check(lookup.raw_observers(8) == std::vector<int>({10}) &&
            lookup.raw_observers(12) == std::vector<int>({100}) &&
            lookup.raw_observers(7) == std::vector<int>({5, 10}),
        "fusion callbacks must return raw postings including ACK and suffix");
  Check(raw.RawObservers(8) == std::vector<int>({10}) &&
            raw.RawObservers(12) == std::vector<int>({100}),
        "test fixture must retain ordinary and overlay-only raw conflicts");

  const auto target_info = Info(30, true, 9, 2);
  const auto result = PrepareIndexedFusion(accepted_base, 9, target_info,
                                           staged, 32, matches, lookup);
  Check(result->decision_count() == 4 &&
            result->DecisionAt(0).kind ==
                IndexedFusionDecisionKind::kObserverConflict &&
            result->DecisionAt(1).kind ==
                IndexedFusionDecisionKind::kObserverConflict &&
            result->DecisionAt(2).kind ==
                IndexedFusionDecisionKind::kObserverConflict &&
            result->DecisionAt(3).kind == IndexedFusionDecisionKind::kMerged &&
            result->DecisionAt(3).original_match.point == 7,
        "ordinary and suffix conflicts must skip ID 7 before its later merge");

  std::vector<Observation> accepted_payload;
  for (size_t i = 0; i < result->target_size(); ++i)
    accepted_payload.push_back(result->TargetAt(i));
  overlay.PutFrame(Frame(30, true, 9, 3, accepted_payload));
  const ObservationReadView accepted_raw(root, &overlay);
  const auto canonical =
      CanonicalObservationReadView::ForAcceptedFusion(accepted_raw, *result);

  std::vector<StereoFrame> legacy(4);
  legacy[0].id = 5;
  legacy[0].keyframe = true;
  legacy[0].observations = {Obs(11, 200)};
  legacy[1].id = 10;
  legacy[1].observations = {Obs(7, 10),  Obs(9, 10),   Obs(8, 20),
                            Obs(10, 20), Obs(16, 150), Obs(16, 151)};
  legacy[2].id = 30;
  legacy[2].keyframe = true;
  legacy[2].observations = {Obs(14, 40)};
  legacy[3].id = 100;
  legacy[3].observations = {Obs(12, 20), Obs(13, 20)};
  std::vector<Landmark> landmarks(32);
  StereoMapFusion oracle;
  Check(oracle.Apply(legacy, landmarks, 0, {Obs(7, 90)}).added == 1,
        "legacy oracle must acknowledge the prior add-only observation");
  legacy[0].observations = prior_payload;
  legacy[2].observations = staged;
  const auto expected = oracle.Apply(legacy, landmarks, 2, matches);
  for (auto& frame : legacy) oracle.Canonicalize(frame);
  Check(result->counters().merged == expected.merged &&
            result->counters().added == expected.added &&
            result->counters().conflicts == expected.conflicts,
        "real callback decisions must match unchanged legacy fusion counters");
  Check(accepted_payload.size() == legacy[2].observations.size(),
        "accepted target size must match legacy fusion");
  for (size_t i = 0; i < accepted_payload.size(); ++i)
    Check(SameObservation(accepted_payload[i], legacy[2].observations[i]),
          "accepted target payload/order must match legacy fusion");

  for (const auto& frame : legacy) {
    const auto range = canonical.Observations(frame.id);
    CheckRange(range, frame.observations,
               "production canonical range must match the legacy oracle");
  }
  std::set<int> expected_observers;
  std::optional<int> expected_first_keyframe;
  for (const auto& frame : legacy) {
    const bool observed =
        std::any_of(frame.observations.begin(), frame.observations.end(),
                    [&](const Observation& observation) {
                      return oracle.Representative(observation.point) ==
                             result->Canonical(7);
                    });
    if (observed) {
      expected_observers.insert(frame.id);
      if (frame.keyframe &&
          (!expected_first_keyframe || frame.id < *expected_first_keyframe))
        expected_first_keyframe = frame.id;
    }
  }
  const std::vector<int> expected_observer_vector(expected_observers.begin(),
                                                  expected_observers.end());
  Check(canonical.Observers(7) == expected_observer_vector &&
            canonical.FirstKeyframeObserver(7) == expected_first_keyframe,
        "production observer membership and first keyframe must match oracle");
}

void TestSameOverlayMutationInvalidatesViewsButPinsRanges() {
  ObservationArchiveBuilder root_builder(7);
  root_builder.PutFrame(Frame(20, true, 7, 1, {Obs(4, 20, 30, 40, .5f)}));
  const auto root = root_builder.Freeze(7);
  ObservationOverlay overlay(7);
  overlay.PutFrame(Frame(20, true, 8, 2, {Obs(4, 21, 31, 41, .75f)}));
  ObservationReadView raw(root, &overlay);
  const auto lookup = MakeIndexedFusionObservationLookup(raw);
  const auto accepted =
      PrepareIndexedFusion(MakeIdentityAliases({7, 0}), 8, Info(20, true, 8, 2),
                           {Obs(4, 21, 31, 41, .75f)}, 16, {}, lookup);
  CanonicalObservationReadView old_view =
      CanonicalObservationReadView::ForAcceptedFusion(raw, *accepted);
  const auto old_range = old_view.Observations(20);
  Check(old_range.info().last_seq == 8 && old_range.info().revision == 2 &&
            old_range.info().frame_id == 20,
        "captured range must retain full pre-mutation provenance");

  overlay.PutFrame(Frame(20, true, 9, 3, {Obs(5, 22, 32, 42, .875f)}));
  auto throws_logic_error = [](auto&& operation) {
    try {
      operation();
    } catch (const std::logic_error&) {
      return true;
    }
    return false;
  };
  Check(throws_logic_error([&] { old_view.Observations(20); }) &&
            throws_logic_error([&] { old_view.Observers(4); }) &&
            throws_logic_error([&] { old_view.FirstKeyframeObserver(4); }),
        "all old canonical view queries must reject a changed overlay");
  Check(throws_logic_error([&] { raw.session(); }) &&
            throws_logic_error([&] { lookup.raw_observers(4); }) &&
            throws_logic_error([&] { lookup.frame_info(20); }),
        "old raw session and callbacks must reject a changed overlay");
  Check(
      throws_logic_error([&] {
        CanonicalObservationReadView stale(raw, MakeIdentityAliases({7, 0}), 8);
      }) &&
          throws_logic_error([&] {
            CanonicalObservationReadView stale =
                CanonicalObservationReadView::ForAcceptedFusion(raw, *accepted);
          }) &&
          throws_logic_error([&] { MakeIndexedFusionObservationLookup(raw); }),
      "stale canonical construction and callback binding must reject mutation");
  Check(old_range.info().last_seq == 8 && old_range.info().revision == 2 &&
            old_range.size() == 1 &&
            SameObservation(old_range.at(0), Obs(4, 21, 31, 41, .75f)),
        "old owning range must retain complete payload and provenance");

  ObservationReadView fresh_raw(root, &overlay);
  const auto fresh_lookup = MakeIndexedFusionObservationLookup(fresh_raw);
  const auto fresh_result =
      PrepareIndexedFusion(MakeIdentityAliases({7, 0}), 9, Info(20, true, 9, 3),
                           {Obs(5, 22, 32, 42, .875f)}, 16, {}, fresh_lookup);
  const auto fresh =
      CanonicalObservationReadView::ForAcceptedFusion(fresh_raw, *fresh_result);
  Check(
      fresh.Observers(4).empty() &&
          fresh.Observers(5) == std::vector<int>({20}) &&
          SameObservation(fresh.Observations(20).at(0),
                          Obs(5, 22, 32, 42, .875f)),
      "fresh canonical reads must observe the replacement and posting removal");
}
struct FusionScene {
  std::vector<StereoFrame> frames;
  std::vector<Landmark> points;
  StereoMapFusion fusion;
  int current = 2;
  std::vector<Observation> matches;
};

FusionScene MakeFusionScene(bool close_match) {
  FusionScene scene;
  scene.frames.resize(3);
  scene.frames[0].id = 0;
  scene.frames[0].keyframe = true;
  scene.frames[0].observations = {Obs(0, 10, 10), Obs(1, 50, 60)};
  scene.frames[1].id = 1;
  scene.frames[1].observations = {Obs(0, 11, 10)};
  scene.frames[2].id = 2;
  scene.frames[2].keyframe = true;
  scene.frames[2].observations = {Obs(0, 10, 10)};
  scene.points.resize(8);
  for (size_t i = 0; i < scene.points.size(); ++i)
    scene.points[i].position = Vector3(i, -static_cast<double>(i), 5 + i);
  scene.matches = {Obs(2, 100, 100), Obs(3, close_match ? 10.4f : 200.f,
                                         close_match ? 10.2f : 200.f)};
  return scene;
}

void CheckSameFrames(const std::vector<StereoFrame>& expected,
                     const std::vector<StereoFrame>& actual) {
  Check(expected.size() == actual.size(), "frame count");
  for (size_t i = 0; i < expected.size(); ++i) {
    Check(expected[i].observations.size() == actual[i].observations.size(),
          "observation count");
    for (size_t j = 0; j < expected[i].observations.size(); ++j)
      Check(SameObservation(expected[i].observations[j],
                            actual[i].observations[j]),
            "observation payload");
  }
}

void CheckSamePoints(const std::vector<Landmark>& expected,
                     const std::vector<Landmark>& actual) {
  Check(expected.size() == actual.size(), "point count");
  for (size_t i = 0; i < expected.size(); ++i)
    Check((expected[i].position.array() == actual[i].position.array()).all(),
          "point position");
}

void TestFastFusionMatchesLegacy() {
  for (const bool close_match : {false, true}) {
    FusionScene legacy = MakeFusionScene(close_match);
    FusionScene fast = MakeFusionScene(close_match);
    const MapFusionResult legacy_result = legacy.fusion.Apply(
        legacy.frames, legacy.points, legacy.current, legacy.matches, false);
    const MapFusionResult fast_result = fast.fusion.Apply(
        fast.frames, fast.points, fast.current, fast.matches, true);
    Check(legacy_result.merged == fast_result.merged &&
              legacy_result.added == fast_result.added &&
              legacy_result.conflicts == fast_result.conflicts,
          "fast fusion counters");
    CheckSameFrames(legacy.frames, fast.frames);
    CheckSamePoints(legacy.points, fast.points);
    for (size_t i = 0; i < legacy.points.size(); ++i)
      Check(legacy.fusion.Representative(static_cast<int>(i)) ==
                fast.fusion.Representative(static_cast<int>(i)),
            "fast fusion representative");

    FusionScene targeted = MakeFusionScene(close_match);
    const MapFusionResult targeted_result =
        targeted.fusion.Apply(targeted.frames, targeted.points,
                              targeted.current, targeted.matches, true, true);
    Check(legacy_result.merged == targeted_result.merged &&
              legacy_result.added == targeted_result.added &&
              legacy_result.conflicts == targeted_result.conflicts,
          "targeted fusion counters");
    CheckSameFrames(legacy.frames, targeted.frames);
    CheckSamePoints(legacy.points, targeted.points);
    for (size_t i = 0; i < legacy.points.size(); ++i)
      Check(legacy.fusion.Representative(static_cast<int>(i)) ==
                targeted.fusion.Representative(static_cast<int>(i)),
            "targeted fusion representative");
  }
}

void TestCanonicalizeAllMatchesLegacy() {
  FusionScene scene = MakeFusionScene(true);
  scene.fusion.Apply(scene.frames, scene.points, scene.current, scene.matches,
                     false);
  scene.frames[0].observations.push_back(Obs(0, 200));
  scene.frames[0].observations.push_back(Obs(99, 300));
  std::vector<StereoFrame> legacy = scene.frames;
  std::vector<StereoFrame> combined = scene.frames;
  for (auto& frame : legacy) scene.fusion.Canonicalize(frame);
  scene.fusion.CanonicalizeAll(combined, scene.points.size());
  CheckSameFrames(legacy, combined);
}

}  // namespace

void RunCanonicalFusionTests() {
  TestRealStoreBindingMatchesLegacyOracle();
  TestSameOverlayMutationInvalidatesViewsButPinsRanges();
  TestFastFusionMatchesLegacy();
  TestCanonicalizeAllMatchesLegacy();
}
