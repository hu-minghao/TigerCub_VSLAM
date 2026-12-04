#include <functional>
#include <iostream>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "extras/vslam_keyframe_localization/canonical_observations.h"
#include "extras/vslam_keyframe_localization/indexed_fusion.h"
#include "extras/vslam_keyframe_localization/stereo_map_fusion.h"

void RunCanonicalFusionTests();

namespace {
using keyframe::AliasBuilder;
using keyframe::AliasRevision;
using keyframe::CanonicalObservationRange;
using keyframe::CanonicalObservationReadView;
using keyframe::FrozenObservationFrame;
using keyframe::FusionObservationLookup;
using keyframe::IndexedFusionDecisionKind;
using keyframe::MakeIdentityAliases;
using keyframe::MakeIndexedFusionObservationLookup;
using keyframe::MapCoordinateEpoch;
using keyframe::MaterializeAliases;
using keyframe::Observation;
using keyframe::ObservationArchiveBuilder;
using keyframe::ObservationFrameInfo;
using keyframe::ObservationOverlay;
using keyframe::ObservationReadView;
using keyframe::ObservationSnapshot;
using keyframe::PrepareIndexedFusion;
using keyframe::StereoFrame;
using keyframe::StereoMapFusion;

void Check(bool condition, const std::string& message) {
  if (!condition) throw std::runtime_error(message);
}

Observation Obs(int point, float x, float right = 10, float right_y = 11,
                float weight = 1) {
  Observation value;
  value.point = point;
  value.pixel = cv::Point2f(x, x + 1);
  value.right = right;
  value.right_y = right_y;
  value.weight = weight;
  return value;
}

ObservationFrameInfo Info(int frame, bool keyframe, uint64_t seq,
                          uint64_t revision, uint64_t session = 7) {
  return {session, frame, keyframe, seq, revision};
}

FrozenObservationFrame Frame(int id, bool keyframe, uint64_t seq,
                             uint64_t revision,
                             std::vector<Observation> observations,
                             uint64_t session = 7) {
  return FrozenObservationFrame(Info(id, keyframe, seq, revision, session),
                                std::move(observations));
}

std::shared_ptr<const ObservationSnapshot> BarrierRoot() {
  ObservationArchiveBuilder builder(7);
  builder.PutFrame(
      Frame(5, true, 8, 1, {Obs(1, 5, 20, 21, .25f), Obs(1, 6, 30, 31, .75f)}));
  builder.PutFrame(Frame(10, false, 8, 1, {Obs(2, 10)}));
  builder.PutFrame(Frame(100, false, 8, 1,
                         {Obs(3, 100, 40, 41, .5f), Obs(3, 101, 50, 51, 1)}));
  builder.PutFrame(Frame(20, true, 7, 1, {Obs(4, 20)}));
  return builder.Freeze(8);
}

std::unique_ptr<const keyframe::IndexedFusionResult> EmptyAccepted(
    ObservationReadView raw, std::shared_ptr<const AliasRevision> aliases,
    ObservationFrameInfo target) {
  const FusionObservationLookup lookup =
      MakeIndexedFusionObservationLookup(std::move(raw));
  return PrepareIndexedFusion(std::move(aliases), target.last_seq, target, {},
                              64, {}, lookup);
}

void CheckPayload(const Observation& actual, const Observation& expected) {
  Check(actual.point == expected.point && actual.pixel == expected.pixel &&
            actual.right == expected.right &&
            actual.right_y == expected.right_y &&
            actual.weight == expected.weight,
        "canonical observation must preserve the first raw payload");
}

void BarrierUsesEffectiveRecordSequenceAndPreservesRawDuplicates() {
  auto root = BarrierRoot();
  ObservationOverlay overlay(7);
  // A distinct planner target is replaced at each accepted barrier. Historical
  // frame 5 remains untouched so this range itself must enforce the cutoff.
  overlay.PutFrame(Frame(20, true, 8, 2, {}));
  AliasBuilder alias_builder(MakeIdentityAliases({7, 0}));
  alias_builder.Unite(3, 2);
  const auto aliases = MaterializeAliases(alias_builder.Freeze());
  ObservationReadView raw_at_n(root, &overlay);
  Check(raw_at_n.RawObservations(5).size() == 2,
        "raw historical frame 5 must retain both duplicate payloads");
  auto accepted_n = EmptyAccepted(raw_at_n, aliases, Info(20, true, 8, 2));
  Check(accepted_n->AcceptedUnions().empty(),
        "zero-union accepted fusion must still establish the barrier");
  CanonicalObservationReadView at_n =
      CanonicalObservationReadView::ForAcceptedFusion(raw_at_n, *accepted_n);
  const auto history_n = at_n.Observations(5);
  Check(history_n.size() == 1,
        "records at the accepted sequence must deduplicate by first class");
  CheckPayload(history_n.at(0), Obs(1, 5, 20, 21, .25f));
  const auto suffix_n = at_n.Observations(100);
  Check(
      suffix_n.size() == 1 && suffix_n.at(0).pixel.x == 100 &&
          suffix_n.at(0).point == 2,
      "larger frame IDs at the equality boundary must dedupe and canonicalize");
  Check(raw_at_n.RawObservations(5).size() == 2 &&
            raw_at_n.RawObservations(5).at(1).pixel.x == 6,
        "canonical reads must leave raw historical payloads unchanged");
  overlay.PutFrame(Frame(110, false, 9, 1,
                         {Obs(3, 110, 60, 61, .5f), Obs(3, 111, 70, 71, 1)}));
  ObservationReadView raw_at_n_with_suffix(root, &overlay);
  CanonicalObservationReadView old_barrier_with_suffix =
      CanonicalObservationReadView::ForAcceptedFusion(raw_at_n_with_suffix,
                                                      *accepted_n);
  const auto future_n = old_barrier_with_suffix.Observations(110);
  Check(future_n.size() == 2 && future_n.at(0).pixel.x == 110 &&
            future_n.at(1).pixel.x == 111 && future_n.at(0).point == 2 &&
            future_n.at(1).point == 2,
        "post-barrier records must preserve multiplicity while canonicalizing "
        "IDs");
  overlay.PutFrame(Frame(
      5, true, 9, 2, {Obs(3, 15, 70, 71, .125f), Obs(3, 16, 80, 81, .875f)}));
  overlay.PutFrame(Frame(20, true, 9, 3, {}));
  ObservationReadView raw_at_n1(root, &overlay);
  CanonicalObservationReadView old_barrier_on_replacement =
      CanonicalObservationReadView::ForAcceptedFusion(raw_at_n1, *accepted_n);
  const auto replacement_at_old_barrier =
      old_barrier_on_replacement.Observations(5);
  Check(replacement_at_old_barrier.size() == 2 &&
            replacement_at_old_barrier.at(0).pixel.x == 15 &&
            replacement_at_old_barrier.at(1).pixel.x == 16 &&
            replacement_at_old_barrier.at(0).point == 2,
        "a seq n+1 replacement must retain duplicates under the old barrier");
  const auto next_aliases =
      keyframe::MaterializeIndexedFusionAliases(*accepted_n);
  auto accepted_n1 =
      EmptyAccepted(raw_at_n1, next_aliases, Info(20, true, 9, 3));
  CanonicalObservationReadView at_n1 =
      CanonicalObservationReadView::ForAcceptedFusion(raw_at_n1, *accepted_n1);
  const auto history_n1 = at_n1.Observations(5);
  Check(history_n1.size() == 1 && history_n1.at(0).pixel.x == 15 &&
            history_n1.at(0).point == 2,
        "the advanced barrier must dedupe the replacement's first payload");
  Check(raw_at_n1.RawObservations(5).size() == 2 &&
            raw_at_n1.RawObservations(5).at(0).pixel.x == 15 &&
            raw_at_n1.RawObservations(5).at(1).pixel.x == 16,
        "barrier reads must leave replacement raw duplicates unchanged");
  Check(at_n1.Observations(110).size() == 1 &&
            at_n1.Observations(110).at(0).pixel.x == 110,
        "the advanced barrier must dedupe the formerly post-barrier record");

  StereoMapFusion oracle;
  StereoFrame historical;
  historical.id = 5;
  historical.keyframe = true;
  historical.observations = {Obs(3, 15, 70, 71, .125f),
                             Obs(3, 16, 80, 81, .875f)};
  StereoFrame ordinary;
  ordinary.id = 10;
  ordinary.observations = {Obs(2, 10)};
  StereoFrame current;
  current.id = 20;
  current.keyframe = true;
  current.observations = {Obs(2, 20, 20)};
  std::vector<StereoFrame> legacy_frames = {historical, ordinary, current};
  std::vector<keyframe::Landmark> legacy_points(32);
  const auto legacy_result =
      oracle.Apply(legacy_frames, legacy_points, 2, {Obs(3, 20.5f, 20)});
  Check(legacy_result.merged == 1,
        "legacy Apply must exercise its historical canonicalization path");
  Check(legacy_frames[0].observations.size() == history_n1.size(),
        "real legacy Canonicalize must agree on eligible historical range");
  CheckPayload(history_n1.at(0), legacy_frames[0].observations.at(0));
}

void RealRawLookupAndSparseAcceptedAliasesDriveCanonicalMembership() {
  auto root_builder = std::make_shared<ObservationArchiveBuilder>(7);
  root_builder->PutFrame(
      Frame(5, true, 7, 1, {Obs(8, 5, 20, 21, .25f), Obs(3, 6, 30, 31, .75f)}));
  root_builder->PutFrame(Frame(10, false, 7, 1, {Obs(3, 10)}));
  root_builder->PutFrame(Frame(20, true, 7, 1, {Obs(10, 20)}));
  const auto root = root_builder->Freeze(7);
  ObservationOverlay overlay(7);
  overlay.PutFrame(Frame(20, true, 8, 2, {Obs(10, 20)}));
  ObservationReadView raw(root, &overlay);

  auto identity = MakeIdentityAliases({7, 0});
  AliasBuilder alias_builder(identity);
  alias_builder.Unite(8, 9);
  alias_builder.Unite(8, 3);  // rank root 8 differs from public minimum 3
  auto sparse_base = MaterializeAliases(alias_builder.Freeze());
  Check(
      sparse_base->Canonical(8) == 3 &&
          sparse_base->Members(3) == std::vector<int>({3, 8, 9}),
      "test requires a materialized sparse alias class with complete members");

  const auto target = Info(20, true, 8, 2);
  const auto lookup = MakeIndexedFusionObservationLookup(raw);
  auto accepted = PrepareIndexedFusion(sparse_base, 8, target, {Obs(10, 20)},
                                       64, {Obs(8, 20.5f)}, lookup);
  Check(
      accepted->decision_count() == 1 &&
          accepted->DecisionAt(0).kind == IndexedFusionDecisionKind::kMerged &&
          accepted->Canonical(8) == 3 && accepted->Canonical(10) == 3,
      "real-store raw callbacks must admit the nonconflicting planner merge");
  Check(raw.RawObservers(8) == std::vector<int>({5}) &&
            raw.RawObservers(3) == std::vector<int>({5, 10}),
        "the lookup must preserve raw postings for planner member enumeration");

  std::vector<Observation> accepted_target;
  for (size_t i = 0; i < accepted->target_size(); ++i)
    accepted_target.push_back(accepted->TargetAt(i));
  Check(accepted_target.size() == 1 && accepted_target.front().point == 3,
        "accepted target replacement must contain the merged canonical class");
  overlay.PutFrame(Frame(20, true, 8, 3, accepted_target));
  ObservationReadView accepted_raw(root, &overlay);
  CanonicalObservationReadView view =
      CanonicalObservationReadView::ForAcceptedFusion(accepted_raw, *accepted);
  Check(
      view.Observers(8) == std::vector<int>({5, 10, 20}) &&
          view.FirstKeyframeObserver(10) == std::optional<int>(5),
      "complete alias members must yield sorted observers and first keyframe");
  const auto canonical_history = view.Observations(5);
  Check(canonical_history.size() == 1 && canonical_history.at(0).point == 3,
        "range payloads must map through sparse accepted aliases and dedupe");
  Check(canonical_history.at(0).pixel.x == 5 &&
            canonical_history.at(0).right_y == 21 &&
            canonical_history.at(0).weight == .25f,
        "canonical range must retain the first matching raw payload");
  const auto canonical_ordinary = view.Observations(10);
  const auto canonical_target = view.Observations(20);
  Check(canonical_ordinary.size() == 1 && canonical_ordinary.at(0).point == 3 &&
            canonical_target.size() == 1 && canonical_target.at(0).point == 3,
        "ordinary and accepted target ranges must use the final alias class");

  StereoMapFusion legacy;
  std::vector<keyframe::Landmark> points(64);
  StereoFrame historical;
  historical.id = 5;
  historical.keyframe = true;
  historical.observations = {Obs(8, 5, 20, 21, .25f)};
  StereoFrame ordinary;
  ordinary.id = 10;
  ordinary.observations = {Obs(3, 10)};
  StereoFrame current;
  current.id = 20;
  current.keyframe = true;
  current.observations = {Obs(3, 20)};
  std::vector<StereoFrame> frames = {historical, ordinary, current};
  Check(legacy.Apply(frames, points, 2, {Obs(8, 20.5f)}).merged == 1,
        "legacy Apply must construct the preexisting sparse alias class");
  frames[0].observations = {Obs(8, 5, 20, 21, .25f), Obs(3, 6, 30, 31, .75f)};
  frames[2].observations = {Obs(10, 20)};
  Check(legacy.Apply(frames, points, 2, {Obs(8, 20.5f)}).merged == 1,
        "legacy Apply must independently accept the current target fusion");
  CheckPayload(canonical_history.at(0), frames[0].observations.at(0));
  CheckPayload(canonical_ordinary.at(0), frames[1].observations.at(0));
  CheckPayload(canonical_target.at(0), frames[2].observations.at(0));
}

void RangeOwnsRecordAndAliasWhileViewsCallbacksExpireByGeneration() {
  CanonicalObservationRange saved = [&] {
    auto root_builder = std::make_shared<ObservationArchiveBuilder>(7);
    root_builder->PutFrame(Frame(20, true, 7, 1, {Obs(4, 20, 30, 40, .5f)}));
    auto root = root_builder->Freeze(7);
    auto overlay = std::make_unique<ObservationOverlay>(7);
    overlay->PutFrame(Frame(20, true, 8, 2, {Obs(4, 21, 31, 41, .75f)}));
    ObservationReadView raw(root, overlay.get());
    const auto aliases = MakeIdentityAliases({7, 0});
    auto accepted = EmptyAccepted(raw, aliases, Info(20, true, 8, 2));
    CanonicalObservationReadView view =
        CanonicalObservationReadView::ForAcceptedFusion(raw, *accepted);
    return view.Observations(20);
  }();
  Check(saved.info().frame_id == 20 && saved.info().last_seq == 8 &&
            saved.size() == 1,
        "captured range must own effective record metadata and content");
  CheckPayload(saved.at(0), Obs(4, 21, 31, 41, .75f));
  bool bounds = false;
  try {
    saved.at(1);
  } catch (const std::out_of_range&) {
    bounds = true;
  }
  Check(bounds, "canonical range bounds must throw out_of_range");

  ObservationArchiveBuilder builder(7);
  builder.PutFrame(Frame(20, true, 7, 1, {Obs(4, 20)}));
  const auto root = builder.Freeze(7);
  ObservationOverlay overlay(7);
  overlay.PutFrame(Frame(20, true, 8, 2, {Obs(4, 21)}));
  ObservationReadView raw(root, &overlay);
  auto callbacks = MakeIndexedFusionObservationLookup(raw);
  overlay.PutFrame(Frame(20, true, 9, 3, {Obs(5, 22)}));
  bool session_stale = false;
  try {
    raw.session();
  } catch (const std::logic_error&) {
    session_stale = true;
  }
  Check(session_stale, "session query must validate captured generation");
  bool callback_stale = false;
  try {
    callbacks.raw_observers(4);
  } catch (const std::logic_error&) {
    callback_stale = true;
  }
  Check(callback_stale,
        "bound raw lookup callbacks must reject stale overlays");
  bool metadata_callback_stale = false;
  try {
    callbacks.frame_info(20);
  } catch (const std::logic_error&) {
    metadata_callback_stale = true;
  }
  Check(metadata_callback_stale,
        "bound frame metadata callbacks must reject stale overlays");
  ObservationReadView fresh_raw(root, &overlay);
  CanonicalObservationReadView fresh(fresh_raw, MakeIdentityAliases({7, 0}), 9);
  Check(fresh.Observers(4).empty() &&
            fresh.Observers(5) == std::vector<int>({20}) &&
            fresh.Observations(20).at(0).point == 5,
        "fresh views must see replacement payloads and removed raw postings");
  Check(saved.at(0).pixel.x == 21,
        "already captured ranges remain stable after source mutation");
}

void AdmissionValidationAndUnknownQueries() {
  ObservationArchiveBuilder builder(7);
  builder.PutFrame(Frame(20, true, 1, 1, {}));
  const auto root = builder.Freeze(1);
  ObservationReadView raw(root);
  bool null_alias = false;
  try {
    CanonicalObservationReadView invalid(raw, nullptr, 0);
  } catch (const std::invalid_argument&) {
    null_alias = true;
  }
  Check(null_alias, "null alias revision must be rejected");
  bool wrong_session = false;
  try {
    CanonicalObservationReadView invalid(raw, MakeIdentityAliases({8, 0}), 0);
  } catch (const std::invalid_argument&) {
    wrong_session = true;
  }
  Check(wrong_session, "alias revisions from another session must be rejected");
  auto aliases = MakeIdentityAliases({7, 0});
  CanonicalObservationReadView view(raw, aliases, 0);
  Check(view.epoch().session == 7 && view.barrier_seq() == 0 &&
            view.Observers(99).empty() && !view.FirstKeyframeObserver(99),
        "unknown sparse IDs must be singleton classes without archive scans");
  bool negative_point = false;
  try {
    view.Observers(-1);
  } catch (const std::invalid_argument&) {
    negative_point = true;
  }
  bool missing_frame = false;
  try {
    view.Observations(99);
  } catch (const std::out_of_range&) {
    missing_frame = true;
  }
  Check(negative_point && missing_frame,
        "invalid point and unknown frame queries must retain raw exceptions");
  bool negative_frame = false;
  try {
    view.Observations(-1);
  } catch (const std::invalid_argument&) {
    negative_frame = true;
  }
  Check(negative_frame, "negative frame queries must retain raw exceptions");

  ObservationArchiveBuilder newer_builder(7);
  newer_builder.PutFrame(Frame(50, true, 4, 4, {Obs(8, 50)}));
  ObservationOverlay stale_overlay(7);
  stale_overlay.PutFrame(Frame(50, true, 3, 3, {Obs(9, 50)}));
  ObservationReadView root_wins(newer_builder.Freeze(4), &stale_overlay);
  CanonicalObservationReadView root_wins_canonical(
      root_wins, MakeIdentityAliases({7, 0}), 4);
  Check(root_wins_canonical.Observations(50).at(0).point == 8 &&
            root_wins_canonical.Observers(8) == std::vector<int>({50}) &&
            root_wins_canonical.Observers(9).empty(),
        "a newer root must supersede an older overlay in canonical queries");
}
}  // namespace

int main() {
  try {
    BarrierUsesEffectiveRecordSequenceAndPreservesRawDuplicates();
    RealRawLookupAndSparseAcceptedAliasesDriveCanonicalMembership();
    RangeOwnsRecordAndAliasWhileViewsCallbacksExpireByGeneration();
    AdmissionValidationAndUnknownQueries();
    RunCanonicalFusionTests();
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
  std::cout << "canonical observation views passed\n";
  return 0;
}
