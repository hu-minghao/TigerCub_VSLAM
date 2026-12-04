#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <stdexcept>
#include <vector>

#include "extras/vslam_keyframe_localization/indexed_fusion.h"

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

Observation Obs(int point, float x) {
  Observation value;
  value.point = point;
  value.pixel = {x, 0};
  value.right = 0;
  value.right_y = 0;
  value.weight = 1;
  return value;
}

ObservationFrameInfo Info(int id, uint64_t seq = 1) {
  return {4, id, false, seq, 1};
}

void TestValidatesEveryIntersectedObserverBeforeConflict() {
  auto aliases = MakeIdentityAliases({4, 0});
  std::map<int, ObservationFrameInfo> metadata = {{0, Info(0, 4)},
                                                  {100, Info(100, 5)}};
  FusionObservationLookup lookup{[](int point) {
                                   if (point == 1 || point == 2)
                                     return std::vector<int>{100};
                                   return std::vector<int>{};
                                 },
                                 [&](int frame) { return metadata.at(frame); }};
  Throws<std::invalid_argument>(
      [&] {
        PrepareIndexedFusion(aliases, 4, Info(0, 4), {Obs(1, 0)}, 8,
                             {Obs(2, 0)}, lookup);
      },
      "Future observer metadata must reject even an early observer conflict");
  Check(aliases->Canonical(1) == 1 && aliases->epoch().global_epoch == 0,
        "Rejected staging must leave source aliases unchanged");
}

void TestStagedTargetMembershipTracksAddsAndMerges() {
  auto aliases = MakeIdentityAliases({4, 0});
  std::map<int, ObservationFrameInfo> metadata = {{0, Info(0, 2)},
                                                  {7, Info(7)}};
  FusionObservationLookup lookup{[](int) { return std::vector<int>{}; },
                                 [&](int frame) { return metadata.at(frame); }};
  const auto result = PrepareIndexedFusion(aliases, 2, Info(0, 2), {}, 8,
                                           {Obs(1, 0), Obs(2, 0.5F)}, lookup);
  Check(
      result->decision_count() == 2 &&
          result->DecisionAt(0).kind == IndexedFusionDecisionKind::kAdded &&
          result->DecisionAt(1).kind == IndexedFusionDecisionKind::kMerged,
      "An addition must enter staged target membership before the next match");
  Check(result->target_size() == 1 && result->TargetAt(0).point == 1,
        "A merge must replace the matching staged target slot");
  Check(
      result->affected_class_count() == 1 &&
          result->AffectedClassAt(0).observer_frames == std::vector<int>{0},
      "Affected observer output must include current staged target membership");
}

void TestSparseLargeIDAndCallbackLifetime() {
  auto aliases = MakeIdentityAliases({4, 0});
  struct Backing {
    size_t observer_queries = 0;
    size_t metadata_queries = 0;
  };
  std::unique_ptr<const IndexedFusionResult> result;
  std::weak_ptr<Backing> weak_backing;
  {
    auto backing = std::make_shared<Backing>();
    weak_backing = backing;
    FusionObservationLookup lookup{
        [backing](int point) {
          ++backing->observer_queries;
          return point == 2000000000 ? std::vector<int>{500}
                                     : std::vector<int>{};
        },
        [backing](int frame) {
          ++backing->metadata_queries;
          return frame == 0 ? Info(0, 3) : Info(frame);
        }};
    std::vector<Observation> matches = {Obs(2000000000, 2)};
    result = PrepareIndexedFusion(aliases, 3, Info(0, 3), {}, 2000000001,
                                  matches, lookup);
    Check(backing->observer_queries <= 1 && backing->metadata_queries <= 2,
          "Sparse input must query only affected membership entries");
  }
  Check(weak_backing.expired(),
        "Result must not retain callbacks or callback-owned backing state");
  Check(result->base_epoch().global_epoch == 0 &&
            result->target_epoch().global_epoch == 1 &&
            result->commit_seq() == 3 && result->target_info().session == 4 &&
            result->target_info().frame_id == 0 &&
            result->target_info().last_seq == 3 &&
            result->target_info().revision == 1,
        "Value metadata must remain usable after callback backing expires");
  Check(result->counters().added == 1 && result->counters().merged == 0 &&
            result->counters().conflicts == 0 && result->target_size() == 1 &&
            result->decision_count() == 1,
        "All staged values must remain usable after callback backing expires");
  Check(result->Canonical(2000000000) == 2000000000 &&
            result->Members(2000000000) == std::vector<int>{2000000000},
        "Large sparse IDs must not require a dense alias vector");
  Check(result->TargetAt(0).point == 2000000000 &&
            result->DecisionAt(0).original_match.point == 2000000000 &&
            result->DecisionAt(0).kind == IndexedFusionDecisionKind::kAdded &&
            result->AcceptedUnions().empty(),
        "Target, decision, and union values must outlive callback values");
  Check(result->affected_class_count() == 1 &&
            result->AffectedClassAt(0).representative == 2000000000 &&
            result->AffectedClassAt(0).observer_frames ==
                std::vector<int>({0, 500}) &&
            result->AffectedClassAt(0).first_keyframe == std::nullopt,
        "Affected class access must remain valid after callback expiry");
  const auto materialized = MaterializeIndexedFusionAliases(*result);
  Check(materialized->Canonical(2000000000) == 2000000000 &&
            materialized->Members(2000000000) == std::vector<int>{2000000000} &&
            materialized->epoch().global_epoch == 1,
        "Alias materialization must not depend on callback lifetime");
  Throws<std::out_of_range>([&] { result->TargetAt(1); },
                            "Target access must check bounds");
  Throws<std::out_of_range>([&] { result->DecisionAt(1); },
                            "Decision access must check bounds");
  Throws<std::out_of_range>([&] { result->AffectedClassAt(1); },
                            "Affected-class access must check bounds");
}

void TestCallbackFailureAfterLocalUnionDoesNotMutateInputs() {
  auto aliases = MakeIdentityAliases({4, 0});
  std::map<int, ObservationFrameInfo> metadata = {{0, Info(0, 3)}};
  FusionObservationLookup valid{[](int) { return std::vector<int>{}; },
                                [&](int frame) { return metadata.at(frame); }};
  const std::vector<Observation> accepted_target = {Obs(1, 0)};
  const auto accepted = PrepareIndexedFusion(aliases, 3, Info(0, 3),
                                             accepted_target, 8, {}, valid);
  const std::vector<Observation> source_target = {Obs(1, 0)};
  const std::vector<Observation> source_matches = {Obs(2, 0.5F), Obs(3, 0.6F)};
  const auto before_target = source_target;
  const auto before_matches = source_matches;
  const int before_root = aliases->Canonical(1);
  FusionObservationLookup throwing{
      [](int point) {
        if (point == 3) throw std::runtime_error("observer read after union");
        return std::vector<int>{};
      },
      [&](int frame) { return metadata.at(frame); }};
  Throws<std::runtime_error>(
      [&] {
        PrepareIndexedFusion(aliases, 3, Info(0, 3), source_target, 8,
                             source_matches, throwing);
      },
      "A later callback failure must propagate after the first local union");
  Check(
      source_target.size() == before_target.size() &&
          source_target[0].point == before_target[0].point &&
          source_matches.size() == before_matches.size() &&
          source_matches[0].point == before_matches[0].point &&
          source_matches[1].point == before_matches[1].point &&
          aliases->Canonical(1) == before_root && aliases->Canonical(2) == 2 &&
          aliases->epoch().global_epoch == 0,
      "Failed preparation must leave caller payloads and alias root unchanged");
  Check(accepted->commit_seq() == 3 && accepted->TargetAt(0).point == 1 &&
            accepted->Canonical(1) == 1 &&
            MaterializeIndexedFusionAliases(*accepted)->Canonical(1) == 1,
        "A previously accepted staged result must remain unchanged after "
        "failure");
}

void TestAdmissionAndCallbackValidation() {
  auto identity = MakeIdentityAliases({4, 0});
  const ObservationFrameInfo target_info = Info(0, 3);
  FusionObservationLookup valid{
      [](int) { return std::vector<int>{}; },
      [&](int frame) { return frame == 0 ? target_info : Info(frame); }};
  auto prepare = [&](std::shared_ptr<const AliasRevision> base,
                     ObservationFrameInfo info, size_t count,
                     const FusionObservationLookup& lookup) {
    return PrepareIndexedFusion(std::move(base), 3, info, {}, count, {},
                                lookup);
  };
  Throws<std::invalid_argument>(
      [&] { prepare(nullptr, target_info, 8, valid); },
      "Null alias roots must reject staging");

  AliasBuilder sparse_builder(identity);
  sparse_builder.Unite(1, 2);
  auto sparse = sparse_builder.Freeze();
  Throws<std::invalid_argument>([&] { prepare(sparse, target_info, 8, valid); },
                                "Sparse alias roots must reject staging");
  auto max_epoch =
      MakeIdentityAliases({4, std::numeric_limits<uint64_t>::max()});
  Throws<std::overflow_error>(
      [&] { prepare(max_epoch, target_info, 8, valid); },
      "Maximum alias epochs must reject staging");
  Throws<std::invalid_argument>(
      [&] { prepare(identity, Info(0, 4), 8, valid); },
      "Target metadata after the commit barrier must reject staging");
  Throws<std::invalid_argument>(
      [&] {
        prepare(identity, ObservationFrameInfo{5, 0, false, 3, 1}, 8, valid);
      },
      "Target sessions must match the materialized alias root");
  Throws<std::invalid_argument>(
      [&] {
        FusionObservationLookup missing;
        prepare(identity, target_info, 8, missing);
      },
      "Both observer callbacks are required");
  Throws<std::invalid_argument>(
      [&] {
        FusionObservationLookup wrong_target{
            [](int) { return std::vector<int>{}; },
            [](int frame) { return Info(frame, 2); }};
        prepare(identity, target_info, 8, wrong_target);
      },
      "The target callback must return the supplied provenance exactly");
  Throws<std::runtime_error>(
      [&] {
        FusionObservationLookup throwing{[](int) { return std::vector<int>{}; },
                                         [](int) -> ObservationFrameInfo {
                                           throw std::runtime_error("read");
                                         }};
        prepare(identity, target_info, 8, throwing);
      },
      "Callback exceptions must propagate to the caller");

  AliasBuilder known_builder(identity);
  known_builder.Unite(1, 2);
  auto known = MaterializeAliases(known_builder.Freeze());
  Throws<std::invalid_argument>(
      [&] { prepare(known, target_info, 2, valid); },
      "Retained alias members must fit the declared point count");
  Throws<std::invalid_argument>(
      [&] {
        prepare(identity, target_info,
                static_cast<size_t>(std::numeric_limits<int>::max()) + 2U,
                valid);
      },
      "Point counts must stay within signed stable-ID range");
}

void TestLegacyMatchPayloadValidationAndMetadataCaching() {
  auto aliases = MakeIdentityAliases({4, 0});
  size_t target_queries = 0;
  FusionObservationLookup lookup{[](int) { return std::vector<int>{}; },
                                 [&](int frame) {
                                   if (frame == 0) ++target_queries;
                                   return Info(frame, 2);
                                 }};
  Observation unusual = Obs(1, 1);
  unusual.right_y = std::numeric_limits<float>::quiet_NaN();
  unusual.weight = std::numeric_limits<float>::quiet_NaN();
  const auto result =
      PrepareIndexedFusion(aliases, 2, Info(0, 2), {}, 8, {unusual}, lookup);
  Check(result->counters().added == 1 && target_queries == 1,
        "Legacy match admission must ignore right_y/weight and cache target "
        "metadata");
  Check(std::isnan(result->TargetAt(0).right_y) &&
            std::isnan(result->TargetAt(0).weight),
        "Legacy match payload fields must survive unchanged");
}

void TestObserverPostingAndIdentityValidation() {
  auto aliases = MakeIdentityAliases({4, 0});
  const auto target = Info(0, 2);
  for (const std::vector<int>& posting :
       {std::vector<int>{2, 1}, std::vector<int>{1, 1}, std::vector<int>{-1}}) {
    FusionObservationLookup lookup{
        [&](int) { return posting; },
        [&](int frame) { return frame == 0 ? target : Info(frame); }};
    Throws<std::invalid_argument>(
        [&] {
          PrepareIndexedFusion(aliases, 2, target, {}, 8, {Obs(1, 0)}, lookup);
        },
        "Observer postings must be sorted, unique, and nonnegative");
  }
  FusionObservationLookup wrong_observer{
      [](int) { return std::vector<int>{7}; },
      [&](int frame) {
        if (frame == 0) return target;
        return ObservationFrameInfo{9, frame, false, 1, 1};
      }};
  Throws<std::invalid_argument>(
      [&] {
        PrepareIndexedFusion(aliases, 2, target, {}, 8, {Obs(1, 0)},
                             wrong_observer);
      },
      "Observer metadata sessions must match the pinned operation");
  for (const ObservationFrameInfo& invalid :
       {ObservationFrameInfo{4, 8, false, 1, 1},
        ObservationFrameInfo{4, 7, false, 0, 1},
        ObservationFrameInfo{4, 7, false, 1, 0}}) {
    FusionObservationLookup invalid_identity{
        [](int) { return std::vector<int>{7}; },
        [&](int frame) { return frame == 0 ? target : invalid; }};
    Throws<std::invalid_argument>(
        [&] {
          PrepareIndexedFusion(aliases, 2, target, {}, 8, {Obs(1, 0)},
                               invalid_identity);
        },
        "Observer identity, sequence, and revision must all be validated");
  }
}

}  // namespace

int main() {
  try {
    TestValidatesEveryIntersectedObserverBeforeConflict();
    TestStagedTargetMembershipTracksAddsAndMerges();
    TestSparseLargeIDAndCallbackLifetime();
    TestCallbackFailureAfterLocalUnionDoesNotMutateInputs();
    TestAdmissionAndCallbackValidation();
    TestLegacyMatchPayloadValidationAndMetadataCaching();
    TestObserverPostingAndIdentityValidation();
    std::cout << "indexed fusion validation tests passed\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
