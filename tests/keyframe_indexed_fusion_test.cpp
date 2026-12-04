#include <algorithm>
#include <cmath>
#include <iostream>
#include <map>
#include <set>
#include <stdexcept>
#include <vector>

#include "extras/vslam_keyframe_localization/indexed_fusion.h"
#include "extras/vslam_keyframe_localization/stereo_map_fusion.h"

namespace {
using namespace keyframe;

void Check(bool value, const char* message) {
  if (!value) throw std::runtime_error(message);
}

template <class Exception, class Function>
void Throws(Function function, const char* message) {
  bool threw = false;
  try {
    function();
  } catch (const Exception&) {
    threw = true;
  }
  Check(threw, message);
}

Observation Obs(int point, float x, float right = 0) {
  Observation value;
  value.point = point;
  value.pixel = {x, 0};
  value.right = right;
  value.right_y = 0;
  value.weight = 1;
  return value;
}

bool SameObservation(const Observation& a, const Observation& b) {
  return a.point == b.point && a.pixel.x == b.pixel.x &&
         a.pixel.y == b.pixel.y && a.right == b.right &&
         a.right_y == b.right_y && a.weight == b.weight;
}

ObservationFrameInfo Info(int id, bool keyframe, uint64_t seq = 1,
                          uint64_t revision = 1) {
  return {7, id, keyframe, seq, revision};
}

struct HistoricalFrame {
  ObservationFrameInfo info;
  std::vector<Observation> observations;
};

void MaterializeThrough(uint64_t barrier, const IndexedFusionResult& result,
                        std::vector<HistoricalFrame>* frames) {
  for (auto& frame : *frames) {
    if (frame.info.last_seq > barrier) continue;
    std::set<int> seen;
    std::vector<Observation> canonical;
    for (auto observation : frame.observations) {
      observation.point = result.Canonical(observation.point);
      if (seen.insert(observation.point).second)
        canonical.push_back(observation);
    }
    frame.observations = std::move(canonical);
  }
}

void TestOrderedDecisionsMatchLegacyFusion() {
  auto aliases = MakeIdentityAliases({7, 0});
  std::vector<StereoFrame> legacy(6);
  for (int id = 0; id < static_cast<int>(legacy.size()); ++id)
    legacy[id].id = id;
  legacy[0].keyframe = true;
  legacy[0].observations = {Obs(2, 10)};
  legacy[1].observations = {Obs(4, 10)};
  legacy[2].keyframe = true;
  legacy[2].observations = {Obs(2, 10)};
  legacy[3].observations = {Obs(1, 10)};
  legacy[4].keyframe = true;
  legacy[4].observations = {Obs(3, 10), Obs(8, 10)};
  std::vector<Landmark> points(10);
  for (int id = 0; id < 10; ++id)
    points[id].position = Vector3(id + 0.25, id * 2.0 + 0.5, -id - 0.75);
  StereoMapFusion oracle;
  const std::vector<std::vector<Observation>> seeds = {
      {Obs(2, 10), Obs(3, 10.5F)},
      {Obs(4, 10), Obs(5, 10.5F)},
      {Obs(2, 10), Obs(4, 10.5F)},
      {Obs(1, 10), Obs(2, 10.5F)}};
  const std::vector<int> seed_frames = {0, 1, 2, 3};
  for (size_t i = 0; i < seeds.size(); ++i) {
    const auto seeded = oracle.Apply(legacy, points, seed_frames[i], seeds[i]);
    Check(seeded.merged == 1, "Legacy setup must build one union per seed");
  }
  for (auto& frame : legacy) oracle.Canonicalize(frame);

  AliasBuilder builder(aliases);
  builder.Unite(2, 3);
  builder.Unite(4, 5);
  builder.Unite(2, 4);
  builder.Unite(1, 2);
  aliases = MaterializeAliases(builder.Freeze());
  Check(aliases->Canonical(5) == 1 &&
            aliases->Members(1) == std::vector<int>({1, 2, 3, 4, 5}),
        "Public representative must be minimum ID despite rank root 2");

  legacy[5].keyframe = true;
  legacy[5].observations = {Obs(1, 10), Obs(2, 10.5F)};
  std::vector<Observation> staged = legacy[5].observations;
  oracle.Canonicalize(legacy[5]);
  Check(legacy[5].observations.size() == 1 &&
            legacy[5].observations[0].pixel.x == 10,
        "Legacy canonicalization must keep the first aliased payload");
  std::vector<Observation> matches = {
      Obs(2, 10.5F),     // present through the base alias class
      Obs(6, 11.5F),     // merge at the inclusive legacy pixel boundary
      Obs(6, 11.5F),     // prior successful union changes this decision
      Obs(7, 10.5F, 2),  // disparity conflict
      Obs(8, 10.5F),     // ordinary shared observer conflict
      Obs(9, 90),        // add after skipped decisions
      Obs(99, 80),       // invalid ID
      Obs(7, 90),        // skipped point7 remains eligible for a later union
  };
  const std::vector<Landmark> pre_operation_points = points;
  const auto expected = oracle.Apply(legacy, points, 5, matches);
  for (auto& frame : legacy) oracle.Canonicalize(frame);

  std::map<int, std::vector<int>> observers = {{1, {0, 1, 2, 3, 4, 5}},
                                               {2, {0, 1, 2, 3, 4, 5}},
                                               {3, {0, 1, 2, 3, 4}},
                                               {4, {0, 1, 2, 3, 4}},
                                               {5, {0, 1, 2, 3, 4}},
                                               {6, {}},
                                               {7, {}},
                                               {8, {4}},
                                               {9, {}}};
  std::map<int, ObservationFrameInfo> metadata = {
      {0, Info(0, true, 1)},  {1, Info(1, false, 2)}, {2, Info(2, true, 3)},
      {3, Info(3, false, 4)}, {4, Info(4, true, 5)},  {5, Info(5, true, 8, 3)}};
  FusionObservationLookup lookup{[&](int point) { return observers.at(point); },
                                 [&](int frame) { return metadata.at(frame); }};
  const auto result = PrepareIndexedFusion(
      aliases, 8, Info(5, true, 8, 3), staged, points.size(), matches, lookup);
  Check(result->counters().merged == expected.merged &&
            result->counters().added == expected.added &&
            result->counters().conflicts == expected.conflicts,
        "Indexed counters must match unchanged legacy Apply");
  Check(result->target_size() == legacy[5].observations.size(),
        "Indexed target size must match canonicalized legacy target");
  for (size_t i = 0; i < result->target_size(); ++i)
    Check(SameObservation(result->TargetAt(i), legacy[5].observations[i]),
          "First target payload and order must match legacy canonicalization");
  Check(
      result->decision_count() == matches.size() &&
          result->DecisionAt(0).kind == IndexedFusionDecisionKind::kPresent &&
          result->DecisionAt(0).original_match.point == 2 &&
          result->DecisionAt(0).effective_match.point == 1 &&
          result->DecisionAt(1).kind == IndexedFusionDecisionKind::kMerged &&
          result->DecisionAt(1).original_match.point == 6 &&
          result->DecisionAt(1).effective_match.point == 1 &&
          result->DecisionAt(1).target_ordinal == 0 &&
          result->DecisionAt(2).kind == IndexedFusionDecisionKind::kPresent,
      "Original IDs, effective IDs, and pre-dedup target ordinal must be kept");
  Check(
      result->DecisionAt(3).kind == IndexedFusionDecisionKind::kPixelConflict &&
          result->DecisionAt(4).kind ==
              IndexedFusionDecisionKind::kObserverConflict &&
          result->DecisionAt(5).kind == IndexedFusionDecisionKind::kAdded &&
          result->DecisionAt(6).kind == IndexedFusionDecisionKind::kInvalid &&
          result->DecisionAt(7).kind == IndexedFusionDecisionKind::kMerged &&
          result->DecisionAt(7).original_match.point == 7 &&
          result->DecisionAt(7).effective_match.point == 7 &&
          result->DecisionAt(7).target_ordinal == 1,
      "Ordered decisions must preserve each legacy admission outcome");
  Check(result->AcceptedUnions().size() == 2 &&
            result->AcceptedUnions()[0].keep == 1 &&
            result->AcceptedUnions()[0].retire == 6 &&
            result->AcceptedUnions()[1].keep == 7 &&
            result->AcceptedUnions()[1].retire == 9 &&
            result->Canonical(7) == 7 &&
            result->Members(9) == std::vector<int>({7, 9}),
        "Skipped pair IDs must remain available for later minimum-ID unions");

  for (int point = 0; point < static_cast<int>(points.size()); ++point) {
    Check(result->Canonical(point) == oracle.Representative(point),
          "Every canonical ID must match the independent legacy oracle");
    std::vector<int> expected_members;
    for (int raw = 0; raw < static_cast<int>(points.size()); ++raw)
      if (oracle.Representative(raw) == oracle.Representative(point))
        expected_members.push_back(raw);
    Check(result->Members(point) == expected_members,
          "Complete raw members must match the legacy oracle");
  }
  std::vector<Landmark> staged_points = pre_operation_points;
  for (int point = 0; point < static_cast<int>(staged_points.size()); ++point)
    staged_points[point].position =
        pre_operation_points[result->Canonical(point)].position;
  oracle.Synchronize(points);
  for (int point = 0; point < static_cast<int>(points.size()); ++point) {
    const auto& actual = staged_points[point].position;
    const auto& oracle_position = points[point].position;
    Check(actual.x() == oracle_position.x() &&
              actual.y() == oracle_position.y() &&
              actual.z() == oracle_position.z(),
          "Test-side final-representative geometry must match legacy "
          "Synchronize");
  }

  std::map<int, std::set<int>> derived_observers;
  std::map<int, std::optional<int>> derived_keyframes;
  for (const auto& frame : legacy) {
    std::set<int> classes;
    for (const auto& observation : frame.observations)
      classes.insert(oracle.Representative(observation.point));
    for (int representative : classes) {
      derived_observers[representative].insert(frame.id);
      if (frame.keyframe && (!derived_keyframes[representative] ||
                             frame.id < *derived_keyframes[representative]))
        derived_keyframes[representative] = frame.id;
    }
  }
  Check(result->affected_class_count() == 2,
        "Only classes touched by the successful merge/add are affected");
  for (size_t i = 0; i < result->affected_class_count(); ++i) {
    const auto actual = result->AffectedClassAt(i);
    std::vector<int> frames(derived_observers[actual.representative].begin(),
                            derived_observers[actual.representative].end());
    Check(actual.observer_frames == frames &&
              actual.first_keyframe == derived_keyframes[actual.representative],
          "Affected observers and keyframes must derive from oracle frames");
  }
}

void TestHistoricalAckAndCoobserverConflicts() {
  auto aliases = MakeIdentityAliases({7, 0});
  const auto frame5 = Info(5, true, 7, 2);
  std::map<int, ObservationFrameInfo> metadata = {{5, frame5}};
  std::map<int, std::vector<int>> postings = {{7, {}}, {8, {5}}};
  FusionObservationLookup first_lookup{
      [&](int point) { return postings.at(point); },
      [&](int frame) { return metadata.at(frame); }};
  const std::vector<Observation> prior_payload = {Obs(8, 20)};
  const auto prior = PrepareIndexedFusion(aliases, 7, frame5, prior_payload, 13,
                                          {Obs(7, 80)}, first_lookup);
  Check(prior->DecisionAt(0).kind == IndexedFusionDecisionKind::kAdded &&
            prior->target_info().frame_id == 5 &&
            prior->target_info().last_seq == 7 &&
            prior->TargetAt(0).point == 8 && prior->TargetAt(1).point == 7,
        "Prior add-only ACK must append point7 to historical frame5 payload");
  aliases = MaterializeIndexedFusionAliases(*prior);
  postings[7] = {5};

  const auto current = Info(20, true, 8, 3);
  metadata.emplace(6, Info(6, false, 4, 1));
  metadata.emplace(100, Info(100, false, 8, 1));
  metadata.emplace(20, current);
  postings[8] = {5};
  postings[9] = {6, 20};
  postings[10] = {6};
  postings[11] = {20, 100};
  postings[12] = {100};
  FusionObservationLookup later_lookup{
      [&](int point) { return postings.at(point); },
      [&](int frame) { return metadata.at(frame); }};
  const std::vector<Observation> later_target = {Obs(7, 0), Obs(9, 10),
                                                 Obs(11, 20)};
  const std::vector<Observation> later_matches = {Obs(8, 0.5F), Obs(10, 10.5F),
                                                  Obs(12, 20.5F)};
  const auto later = PrepareIndexedFusion(aliases, 8, current, later_target, 13,
                                          later_matches, later_lookup);
  Check(later->decision_count() == 3 &&
            later->DecisionAt(0).kind ==
                IndexedFusionDecisionKind::kObserverConflict &&
            later->DecisionAt(1).kind ==
                IndexedFusionDecisionKind::kObserverConflict &&
            later->DecisionAt(2).kind ==
                IndexedFusionDecisionKind::kObserverConflict,
        "Historical ACK, ordinary frame, and newest suffix must each block "
        "union");
  Check(later->DecisionAt(0).original_match.point == 8 &&
            later->DecisionAt(1).original_match.point == 10 &&
            later->DecisionAt(2).original_match.point == 12 &&
            later->AcceptedUnions().empty() && later->counters().conflicts == 3,
        "Coobserver outcomes must preserve original proposal payloads");
  Check(
      aliases->Canonical(7) == 7 && aliases->epoch().global_epoch == 1,
      "Later rejected proposals must not mutate the prior accepted alias ACK");
}

void TestZeroUnionBarrierOracleAndReplacementSuffix() {
  auto aliases = MakeIdentityAliases({7, 10});
  const auto target = Info(20, true, 8, 3);
  std::map<int, ObservationFrameInfo> metadata = {{20, target}};
  FusionObservationLookup lookup{[](int) { return std::vector<int>{}; },
                                 [&](int frame) { return metadata.at(frame); }};
  const auto zero =
      PrepareIndexedFusion(aliases, 8, target, {Obs(1, 0)}, 12, {}, lookup);
  std::vector<HistoricalFrame> source = {
      {Info(5, false, 7), {Obs(9, 1), Obs(9, 2)}},
      {Info(6, true, 4), {Obs(9, 3), Obs(9, 4)}},
      {Info(100, false, 8), {Obs(9, 5), Obs(9, 6)}},
      {Info(101, false, 9), {Obs(9, 7), Obs(9, 8)}}};
  std::vector<StereoFrame> legacy(3);
  legacy[0].id = 5;
  legacy[0].observations = source[0].observations;
  legacy[1].id = 6;
  legacy[1].keyframe = true;
  legacy[1].observations = source[1].observations;
  legacy[2].id = 100;
  legacy[2].observations = source[2].observations;
  std::vector<Landmark> points(12);
  StereoMapFusion oracle;
  Check(oracle.Apply(legacy, points, 0, {}).merged == 0,
        "Empty legacy proposal supplies a zero-counter oracle");
  for (auto& frame : legacy) oracle.Canonicalize(frame);
  MaterializeThrough(zero->commit_seq(), *zero, &source);
  for (size_t i = 0; i < 3; ++i) {
    Check(source[i].observations.size() == legacy[i].observations.size() &&
              source[i].observations.size() == 1 &&
              SameObservation(source[i].observations[0],
                              legacy[i].observations[0]),
          "Barrier materialization must match legacy first-occurrence views");
  }
  Check(source[3].observations.size() == 2 &&
            source[3].observations[0].pixel.x == 7,
        "Full replacement at n+1 must retain its duplicate payload until a "
        "barrier");

  aliases = MaterializeIndexedFusionAliases(*zero);
  const auto next_target = Info(20, true, 9, 4);
  metadata[20] = next_target;
  const auto next = PrepareIndexedFusion(aliases, 9, next_target, {Obs(1, 0)},
                                         12, {}, lookup);
  Check(next->commit_seq() == 9 && next->target_info().frame_id == 20 &&
            next->target_info().last_seq == 9 &&
            next->base_epoch().global_epoch == 11 &&
            next->target_epoch().global_epoch == 12,
        "The following barrier must retain replacement provenance and epochs");
  MaterializeThrough(next->commit_seq(), *next, &source);
  Check(
      source[3].observations.size() == 1 &&
          source[3].observations[0].point == 9 &&
          source[3].observations[0].pixel.x == 7,
      "Next barrier must canonicalize the replacement using first occurrence");

  const auto before_target = zero->TargetAt(0);
  const auto before_epoch = zero->target_epoch();
  Throws<std::invalid_argument>(
      [&] {
        PrepareIndexedFusion(aliases, 9, Info(20, true, 10, 4), {Obs(1, 0)}, 12,
                             {}, lookup);
      },
      "Rejected preparation after an accepted barrier must fail validation");
  Check(zero->TargetAt(0).point == before_target.point &&
            zero->TargetAt(0).pixel.x == before_target.pixel.x &&
            zero->target_epoch().global_epoch == before_epoch.global_epoch &&
            zero->commit_seq() == 8,
        "Rejected preparation must leave the prior accepted result unchanged");
}

void TestClosestTieAndInclusiveLegacyThresholds() {
  auto aliases = MakeIdentityAliases({7, 0});
  const ObservationFrameInfo target_info = Info(0, true, 2);
  FusionObservationLookup lookup{
      [](int) { return std::vector<int>{}; },
      [&](int frame) { return frame == 0 ? target_info : Info(frame, false); }};
  const auto tied = PrepareIndexedFusion(
      aliases, 2, target_info, {Obs(1, -1), Obs(2, 1)}, 8, {Obs(3, 0)}, lookup);
  Check(tied->DecisionAt(0).kind == IndexedFusionDecisionKind::kMerged &&
            tied->DecisionAt(0).target_ordinal == 0,
        "Strict closest-distance improvement must keep the first tied slot");
  const auto boundary = PrepareIndexedFusion(
      aliases, 2, target_info, {Obs(1, 0)}, 8, {Obs(2, 1.5F, 1.5F)}, lookup);
  Check(boundary->DecisionAt(0).kind == IndexedFusionDecisionKind::kMerged,
        "Legacy distance and disparity limits include exactly 1.5 pixels");
  const auto beyond = PrepareIndexedFusion(aliases, 2, target_info, {Obs(1, 0)},
                                           8, {Obs(2, 1.5001F)}, lookup);
  Check(beyond->DecisionAt(0).kind == IndexedFusionDecisionKind::kPixelConflict,
        "Legacy pixel admission rejects distances above 1.5");
}

}  // namespace

int main() {
  try {
    TestOrderedDecisionsMatchLegacyFusion();
    TestHistoricalAckAndCoobserverConflicts();
    TestZeroUnionBarrierOracleAndReplacementSuffix();
    TestClosestTieAndInclusiveLegacyThresholds();
    std::cout << "indexed fusion oracle tests passed\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
