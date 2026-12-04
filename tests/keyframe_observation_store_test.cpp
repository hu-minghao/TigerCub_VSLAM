#include <cmath>
#include <functional>
#include <iostream>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <vector>

#include "extras/vslam_keyframe_localization/observation_store.h"

namespace {
using keyframe::FrozenObservationFrame;
using keyframe::Observation;
using keyframe::ObservationArchiveBuilder;
using keyframe::ObservationFrameInfo;
using keyframe::ObservationOverlay;
using keyframe::ObservationRange;
using keyframe::ObservationReadView;
using keyframe::ObservationSnapshot;

static_assert(!std::is_copy_constructible<ObservationSnapshot>::value,
              "Snapshots must not be copy constructible");
static_assert(!std::is_move_constructible<ObservationSnapshot>::value,
              "Snapshots must not be move constructible");
static_assert(!std::is_copy_assignable<ObservationSnapshot>::value,
              "Snapshots must not be copy assignable");
static_assert(!std::is_move_assignable<ObservationSnapshot>::value,
              "Snapshots must not be move assignable");

void Check(bool condition, const std::string& message) {
  if (!condition) throw std::runtime_error(message);
}

Observation Value(int point, float x, float y, float right, float right_y,
                  float weight) {
  Observation observation;
  observation.point = point;
  observation.pixel = cv::Point2f(x, y);
  observation.right = right;
  observation.right_y = right_y;
  observation.weight = weight;
  return observation;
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

bool ThrowsInvalid(const std::function<void()>& call) {
  try {
    call();
  } catch (const std::invalid_argument&) {
    return true;
  }
  return false;
}

bool ThrowsLogic(const std::function<void()>& call) {
  try {
    call();
  } catch (const std::logic_error&) {
    return true;
  }
  return false;
}

bool ThrowsRange(const std::function<void()>& call) {
  try {
    call();
  } catch (const std::out_of_range&) {
    return true;
  }
  return false;
}

std::shared_ptr<const ObservationSnapshot> RootA() {
  ObservationArchiveBuilder builder(7);
  builder.PutFrame(Frame(
      0, true, 1, 1, {Value(1, 1, 2, 3, 4, .25f), Value(1, 5, 6, 7, 8, .75f)}));
  builder.PutFrame(Frame(1, false, 1, 1, {Value(1, 9, 10, -1, -1, 0)}));
  builder.PutFrame(Frame(2, true, 2, 1, {Value(2, 11, 12, 13, 14, 1)}));
  return builder.Freeze(2);
}

void FrozenPayloadAndBuilderSnapshots() {
  auto root = RootA();
  Check(root->session() == 7 && root->watermark() == 2 &&
            root->frame_count() == 3,
        "Freeze must report its session, watermark, and sparse frame count");
  ObservationReadView old_view(root);
  Check(old_view.RawObservers(1) == std::vector<int>({0, 1}),
        "Raw observers must be sorted and unique across duplicate payloads");
  Check(old_view.FirstRawKeyframeObserver(1) == std::optional<int>(0),
        "First keyframe observer must skip ordinary frames");
  auto range = old_view.RawObservations(0);
  Check(range.size() == 2, "Raw range must preserve duplicate observations");
  const Observation first = range.at(0);
  const Observation second = range.at(1);
  Check(first.point == 1 && first.pixel.x == 1 && first.pixel.y == 2 &&
            first.right == 3 && first.right_y == 4 && first.weight == .25f &&
            second.pixel.x == 5 && second.right_y == 8 && second.weight == .75f,
        "Raw payload values and order must survive freezing");
  Check(ThrowsRange([&] { range.at(2); }),
        "Out-of-range payload reads must throw");

  ObservationArchiveBuilder builder(7);
  builder.PutFrame(Frame(100, true, 4, 1, {Value(4, 1, 2, 3, 4, 1)}));
  const auto old_root = builder.Freeze(4);
  ObservationReadView old_root_view(old_root);
  const auto old_range = old_root_view.RawObservations(100);
  builder.PutFrame(Frame(100, true, 5, 2, {Value(5, 5, 6, 7, 8, 2)}));
  builder.PutFrame(Frame(1000, false, 5, 1, {}));
  const auto new_root = builder.Freeze(5);
  ObservationReadView new_view(new_root);
  Check(old_root->frame_count() == 1 &&
            old_root_view.RawObservations(100).at(0).point == 4 &&
            old_range.at(0).right_y == 4,
        "Builder replacement must not mutate existing roots or ranges");
  Check(new_view.RawObservations(100).at(0).point == 5 &&
            new_root->frame_count() == 2,
        "Sparse frame IDs and replacements must appear in later roots");
  Check(ThrowsInvalid([&] { builder.Freeze(4); }),
        "A watermark below a retained record must be rejected");
  Check(builder.Freeze(5)->frame_count() == 2,
        "Rejected Freeze must leave the builder unchanged");
}

void OverlayMembershipGenerationAndRangeLifetime() {
  auto root = RootA();
  ObservationOverlay overlay(7);
  overlay.PutFrame(Frame(0, true, 4, 2, {Value(3, 20, 21, 22, 23, .5f)}));
  overlay.PutFrame(Frame(3, false, 4, 1, {Value(1, 30, 31, 32, 33, 1)}));
  Check(overlay.generation() == 2 && overlay.retained_frame_count() == 2 &&
            overlay.posting_entry_count() == 2,
        "Every successful insertion must advance generation once");
  ObservationReadView view(root, &overlay);
  Check(view.RawObservers(1) == std::vector<int>({1, 3}) &&
            view.RawObservers(3) == std::vector<int>({0}) &&
            !view.FirstRawKeyframeObserver(1),
        "Overlay replacements must remove old root membership and add current "
        "membership");
  auto pinned = view.RawObservations(0);
  overlay.PutFrame(Frame(0, true, 5, 3, {Value(8, 40, 41, 42, 43, .75f)}));
  Check(pinned.size() == 1 && pinned.at(0).point == 3 &&
            pinned.at(0).right_y == 23,
        "A returned range must keep the selected record after overlay update");
  Check(ThrowsLogic([&] { view.RawObservers(1); }),
        "Queries through a view must reject a changed overlay generation");

  ObservationOverlay alternating(7);
  for (int i = 0; i < 100; ++i) {
    alternating.PutFrame(Frame(
        90, true, static_cast<uint64_t>(i + 1), static_cast<uint64_t>(i + 1),
        {Value(i % 2, static_cast<float>(i), 0, -1, -1, 1)}));
  }
  Check(alternating.retained_frame_count() == 1 &&
            alternating.posting_entry_count() == 1 &&
            alternating.generation() == 100,
        "Repeated replacement must retain only current postings");
}

void ValidationAndRootSwitchFiltering() {
  auto root_a = RootA();
  ObservationOverlay overlay(7);
  overlay.PutFrame(Frame(0, true, 3, 3, {Value(3, 1, 1, -1, -1, 1)}));
  ObservationArchiveBuilder intermediate_builder(7);
  intermediate_builder.PutFrame(
      Frame(0, true, 2, 2, {Value(2, 1, 1, -1, -1, 1)}));
  const auto root_b = intermediate_builder.Freeze(2);
  ObservationReadView middle(root_b, &overlay);
  Check(middle.RawObservers(2).empty() &&
            middle.RawObservers(3) == std::vector<int>({0}),
        "Current overlay must filter an intermediate root replacement");

  ObservationArchiveBuilder newer_builder(7);
  newer_builder.PutFrame(Frame(0, true, 4, 4, {Value(4, 1, 1, -1, -1, 1)}));
  const auto root_c = newer_builder.Freeze(4);
  ObservationReadView newer(root_c, &overlay);
  Check(newer.RawObservers(3).empty() &&
            newer.RawObservers(4) == std::vector<int>({0}),
        "A newer immutable root must supersede stale overlay membership");

  ObservationOverlay tied(7);
  tied.PutFrame(Frame(0, true, 1, 1, {Value(7, 1, 1, -1, -1, 1)}));
  ObservationReadView equal(root_a, &tied);
  Check(
      equal.RawObservers(7) == std::vector<int>({0}) &&
          equal.RawObservers(1) == std::vector<int>({1}),
      "Equal stamps must select overlay while retaining unrelated root frames");

  ObservationOverlay wrong_role(7);
  wrong_role.PutFrame(Frame(0, false, 2, 2, {Value(1, 1, 1, -1, -1, 1)}));
  ObservationReadView role_view(root_a, &wrong_role);
  Check(ThrowsInvalid([&] { role_view.RawObservations(0); }),
        "Reading a root/overlay role mismatch must throw");
  Check(ThrowsInvalid([&] { role_view.RawObservers(1); }),
        "Observer resolution must reject affected role mismatches");

  ObservationOverlay empty(7);
  ObservationReadView empty_view(root_a, &empty);
  empty.PutFrame(Frame(8, true, 1, 1, {}));
  Check(ThrowsLogic([&] { empty_view.RawObservers(99); }),
        "The first insertion must stale an existing operation view");
}

void RejectionAndRangeOutlivesViewAndOverlay() {
  ObservationOverlay overlay(7);
  overlay.PutFrame(Frame(50, true, 5, 5, {Value(9, 1, 2, 3, 4, 1)}));
  const auto generation = overlay.generation();
  const auto frames = overlay.retained_frame_count();
  const auto postings = overlay.posting_entry_count();
  ObservationArchiveBuilder empty_builder(7);
  ObservationReadView stable(empty_builder.Freeze(0), &overlay);
  const ObservationRange stable_range = stable.RawObservations(50);
  const auto check_overlay_unchanged = [&] {
    Check(overlay.generation() == generation &&
              overlay.retained_frame_count() == frames &&
              overlay.posting_entry_count() == postings &&
              stable.RawObservers(9) == std::vector<int>({50}) &&
              stable_range.at(0).point == 9 && stable_range.at(0).right_y == 4,
          "Rejected overlay writes must preserve queries and ranges");
  };

  Check(ThrowsInvalid([&] { overlay.PutFrame(Frame(50, false, 6, 6, {})); }),
        "Overlay role changes must reject");
  check_overlay_unchanged();
  Check(ThrowsInvalid([&] { overlay.PutFrame(Frame(50, true, 6, 5, {})); }),
        "Overlay stale revisions must reject");
  check_overlay_unchanged();
  Check(ThrowsInvalid([&] { overlay.PutFrame(Frame(50, true, 4, 6, {})); }),
        "A positive decreasing sequence with a newer revision must reject");
  check_overlay_unchanged();
  Check(ThrowsInvalid([&] { overlay.PutFrame(Frame(51, true, 1, 1, {}, 8)); }),
        "Overlay session mismatches must reject");
  check_overlay_unchanged();

  ObservationRange base_range = [&] {
    auto root_builder = std::make_shared<ObservationArchiveBuilder>(7);
    root_builder->PutFrame(Frame(50, true, 2, 2, {Value(8, 5, 6, 7, 8, 2)}));
    auto snapshot = root_builder->Freeze(2);
    auto local_overlay = std::make_unique<ObservationOverlay>(7);
    ObservationReadView view(snapshot, local_overlay.get());
    return view.RawObservations(50);
  }();
  Check(
      base_range.at(0).point == 8 && base_range.at(0).right_y == 8,
      "Base-selected ranges must survive view, overlay, and root destruction");

  ObservationRange overlay_range = [&] {
    auto root_builder = std::make_shared<ObservationArchiveBuilder>(7);
    root_builder->PutFrame(Frame(70, true, 2, 2, {Value(1, 1, 1, 1, 1, 1)}));
    auto snapshot = root_builder->Freeze(2);
    auto local_overlay = std::make_unique<ObservationOverlay>(7);
    local_overlay->PutFrame(Frame(
        70, true, 3, 3,
        {Value(2, 11, 12, 13, 14, .25f), Value(2, 21, 22, 23, 24, -.5f)}));
    ObservationReadView view(snapshot, local_overlay.get());
    return view.RawObservations(70);
  }();
  Check(overlay_range.info().session == 7 &&
            overlay_range.info().frame_id == 70 &&
            overlay_range.info().last_seq == 3 && overlay_range.size() == 2,
        "Overlay-selected range metadata and multiplicity must survive "
        "destruction");
  const Observation first = overlay_range.at(0);
  const Observation second = overlay_range.at(1);
  Check(first.point == 2 && first.pixel.x == 11 && first.pixel.y == 12 &&
            first.right == 13 && first.right_y == 14 && first.weight == .25f &&
            second.point == 2 && second.pixel.x == 21 && second.pixel.y == 22 &&
            second.right == 23 && second.right_y == 24 && second.weight == -.5f,
        "Overlay-selected ordered payload values must outlive their owners");

  ObservationArchiveBuilder builder(7);
  builder.PutFrame(Frame(60, true, 5, 5, {Value(10, 1, 2, 3, 4, 1)}));
  auto check_builder_unchanged = [&] {
    const auto snapshot = builder.Freeze(5);
    ObservationReadView view(snapshot);
    const auto current_range = view.RawObservations(60);
    Check(snapshot->frame_count() == 1 &&
              view.RawObservers(10) == std::vector<int>({60}) &&
              current_range.at(0).point == 10 &&
              current_range.at(0).right_y == 4,
          "Rejected builder writes must preserve freezes, queries, and ranges");
  };
  const auto original_root = builder.Freeze(5);
  ObservationReadView original_view(original_root);
  const auto original_range = original_view.RawObservations(60);
  Check(ThrowsInvalid([&] { builder.PutFrame(Frame(60, false, 6, 6, {})); }),
        "Builder role changes must reject");
  check_builder_unchanged();
  Check(ThrowsInvalid([&] { builder.PutFrame(Frame(60, true, 6, 6, {}, 8)); }),
        "Builder session mismatches must reject");
  check_builder_unchanged();
  Check(ThrowsInvalid([&] { builder.PutFrame(Frame(60, true, 6, 5, {})); }),
        "Builder stale revisions must reject");
  check_builder_unchanged();
  Check(ThrowsInvalid([&] { builder.PutFrame(Frame(60, true, 4, 6, {})); }),
        "Builder decreasing positive sequences must reject");
  check_builder_unchanged();
  Check(ThrowsInvalid([&] { builder.Freeze(4); }),
        "Builder watermark checks must still hold after rejected writes");
  Check(original_root->frame_count() == 1 && original_range.at(0).point == 10,
        "Rejected builder writes must preserve previously published roots");
}

void InputValidationAndObserverKinds() {
  Check(ThrowsInvalid([&] { FrozenObservationFrame invalid({}, {}); }),
        "Default observation frame metadata must reject");
  Check(ThrowsInvalid([&] { Frame(12, false, 1, 1, {}, 0); }),
        "Frozen frame session zero must reject");
  Check(ThrowsInvalid([&] { ObservationArchiveBuilder invalid(0); }),
        "Zero session must reject");
  Check(ThrowsInvalid([&] { ObservationOverlay invalid(0); }),
        "Zero overlay session must reject");
  Check(ThrowsInvalid([&] { Frame(-1, false, 1, 1, {}); }),
        "Negative frame IDs must reject");
  Check(ThrowsInvalid([&] { Frame(0, false, 0, 1, {}); }),
        "Zero sequence must reject");
  Check(ThrowsInvalid([&] { Frame(0, false, 1, 0, {}); }),
        "Zero revision must reject");
  Check(
      ThrowsInvalid([&] { Frame(0, false, 1, 1, {Value(-1, 0, 0, 0, 0, 1)}); }),
      "Negative point IDs must reject");
  Check(ThrowsInvalid([&] {
          Frame(0, false, 1, 1,
                {Value(1, std::numeric_limits<float>::infinity(), 0, 0, 0, 1)});
        }),
        "Nonfinite pixel values must reject");
  Check(ThrowsInvalid([&] {
          Frame(
              0, false, 1, 1,
              {Value(1, 0, std::numeric_limits<float>::quiet_NaN(), 0, 0, 1)});
        }),
        "Nonfinite pixel y must reject");
  Check(ThrowsInvalid([&] {
          Frame(
              0, false, 1, 1,
              {Value(1, 0, 0, std::numeric_limits<float>::quiet_NaN(), 0, 1)});
        }),
        "Nonfinite right coordinate must reject");
  Check(ThrowsInvalid([&] {
          Frame(
              0, false, 1, 1,
              {Value(1, 0, 0, 0, std::numeric_limits<float>::quiet_NaN(), 1)});
        }),
        "Nonfinite right_y must reject");
  Check(ThrowsInvalid([&] {
          Frame(0, false, 1, 1,
                {Value(1, 0, 0, 0, 0, std::numeric_limits<float>::infinity())});
        }),
        "Nonfinite weight must reject");
  ObservationArchiveBuilder sentinel_builder(7);
  sentinel_builder.PutFrame(FrozenObservationFrame(
      Info(12, false, 1, 1), {Value(4, 1, 2, -1, -2, -.5f)}));
  ObservationReadView sentinel_view(sentinel_builder.Freeze(1));
  Check(sentinel_view.RawObservations(12).at(0).right == -1 &&
            sentinel_view.RawObservations(12).at(0).right_y == -2 &&
            sentinel_view.RawObservations(12).at(0).weight == -.5f,
        "Finite sentinels and negative finite weights must remain unchanged");

  ObservationArchiveBuilder builder(7);
  builder.PutFrame(Frame(5, true, 1, 1, {Value(11, 0, 0, -1, -1, 1)}));
  builder.PutFrame(Frame(8, false, 1, 1, {Value(11, 0, 0, -1, -1, 1)}));
  const auto root = builder.Freeze(1);
  ObservationReadView view(root);
  Check(view.RawObservers(11) == std::vector<int>({5, 8}) &&
            view.FirstRawKeyframeObserver(11) == std::optional<int>(5),
        "The first keyframe observer must not return an ordinary frame");
  Check(view.RawObservers(77).empty() && !view.FirstRawKeyframeObserver(77),
        "Missing nonnegative point lookups must be empty");
  Check(ThrowsInvalid([&] { view.RawObservers(-1); }) &&
            ThrowsInvalid([&] { view.RawObservations(-1); }),
        "Negative point and frame lookup IDs must reject");
  Check(ThrowsRange([&] { view.RawObservations(1234); }),
        "Missing nonnegative frame lookup must throw out_of_range");
  Check(ThrowsInvalid([&] { ObservationReadView null_root(nullptr); }),
        "A null snapshot must reject");
  ObservationOverlay wrong_session(8);
  Check(ThrowsInvalid([&] { ObservationReadView bad(root, &wrong_session); }),
        "Mismatched view and overlay sessions must reject");
}

}  // namespace

int main() {
  try {
    FrozenPayloadAndBuilderSnapshots();
    OverlayMembershipGenerationAndRangeLifetime();
    ValidationAndRootSwitchFiltering();
    RejectionAndRangeOutlivesViewAndOverlay();
    InputValidationAndObserverKinds();
    std::cout << "observation store tests passed\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "observation store test failed: " << error.what() << '\n';
    return 1;
  }
}
