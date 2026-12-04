#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

#include "extras/vslam_keyframe_localization/keyframe_neighborhood.h"
#include "extras/vslam_keyframe_localization/local_ba_neighborhood.h"
using namespace keyframe;
void NeighborhoodSolverChecks();
namespace {
void Check(bool value, const char* message) {
  if (!value) throw std::runtime_error(message);
}
struct Fixture {
  std::vector<Landmark> points;
  std::vector<StereoFrame> frames;
  std::vector<int> keys;
  Fixture(int count, int point_count) : points(point_count), frames(count) {
    for (int j = 0; j < point_count; ++j)
      points[j].position =
          Vector3((j % 8 - 4) * .12, (j / 8 - 2) * .13, 4 + .003 * j);
    for (int i = 0; i < count; ++i) {
      keys.push_back(i);
      frames[i].id = i;
      frames[i].keyframe = true;
    }
  }
  void Observe(int frame, int first, int count) {
    for (int j = first; j < first + count; ++j)
      frames[frame].observations.push_back({j, {320, 240}, 310, 240});
  }
  LocalBundleSelection Select(int window, LocalBaBudget budget) const {
    return SelectLocalBundle(frames, points, keys, window, budget);
  }
};
LocalBaBudget Budget(
    int fixed, int points, int observations,
    LocalBaNeighborhood mode = LocalBaNeighborhood::kCovisibility) {
  return {fixed, points, observations, mode};
}
void Starvation() {
  Fixture f(12, 3000);
  for (int i = 0; i < 12; ++i) f.Observe(i, 0, 3000);
  auto legacy = f.Select(10, {});
  Check(legacy.data.features[0].empty() && legacy.data.features[1].empty(),
        "fixture no longer exposes legacy starvation");
  for (auto mode :
       {LocalBaNeighborhood::kTemporal, LocalBaNeighborhood::kCovisibility}) {
    auto s = f.Select(10, Budget(8, 6000, 24000, mode));
    Check(s.usable && s.active_begin == 2 && s.data.fixed_count == 3 &&
              s.statistics.historical_observations == 3600 &&
              s.statistics.historical_shared_points == 1800 &&
              !s.statistics.no_historical_constraint,
          "activity starvation: shared history missing");
    Check(s.statistics.active_scans == 18000 &&
              s.statistics.historical_scans == 6000 &&
              s.statistics.scanned_observations == 24000 &&
              s.statistics.candidate_scans == 6000 &&
              s.statistics.neighborhood == mode &&
              std::isfinite(s.statistics.selection_ms) &&
              s.statistics.selection_ms >= 0,
          "separate actual scan statistics or strategy identity");
  }
}
void Ranking() {
  Fixture f(4, 40);
  f.Observe(0, 0, 40);
  f.Observe(1, 0, 1);
  f.Observe(2, 0, 40);
  f.Observe(3, 0, 40);
  const auto temporal =
      f.Select(2, Budget(1, 40, 160, LocalBaNeighborhood::kTemporal));
  const auto covis = f.Select(2, Budget(1, 40, 160));
  Check(temporal.frame_ids == std::vector<int>({1, 2, 3}) &&
            covis.frame_ids == std::vector<int>({0, 2, 3}) &&
            temporal.statistics.historical_observations == 1 &&
            temporal.statistics.candidate_scans ==
                covis.statistics.candidate_scans &&
            temporal.statistics.active_scans == covis.statistics.active_scans,
        "temporal and covisibility must rank the same inputs differently");
  Fixture unique(4, 40);
  unique.Observe(0, 0, 2);
  unique.frames[1].observations.assign(100, Observation{0, {0, 0}, 0, 0});
  unique.Observe(2, 0, 40);
  unique.Observe(3, 0, 40);
  Check(unique.Select(2, Budget(1, 40, 400)).frame_ids[0] == 0,
        "candidate shared score counted duplicates instead of unique points");
  unique.frames[0].observations.clear();
  Check(unique.Select(2, Budget(1, 40, 400)).frame_ids[0] == 1,
        "one shared point is a positive candidate without a hidden threshold");
  f.Observe(1, 1, 39);
  f.frames[0].pose.translation.x() = -1;
  f.frames[1].pose.rotation =
      Eigen::AngleAxisd(.5, Vector3::UnitY()).toRotationMatrix();
  Check(f.Select(2, Budget(1, 40, 160)).frame_ids[0] == 0,
        "pure rotation beat useful world-ray baseline");
  f.frames[0].pose = {};
  Check(f.Select(2, Budget(1, 40, 160)).frame_ids[0] == 1,
        "equal scores must prefer recent history deterministically");
  f.frames[3].pose.translation.x() = -2;
  f.frames[0].pose.translation.x() = -2;
  Check(f.Select(2, Budget(1, 40, 160)).frame_ids[0] == 1,
        "baseline must use latest retained free observer");
  for (auto& p : f.points) p.position = Vector3::Zero();
  for (auto& frame : f.frames) frame.pose = {};
  Check(f.Select(2, Budget(1, 40, 160)).frame_ids[0] == 1,
        "zero rays must yield a finite deterministic tie");
  for (auto& p : f.points) p.position = Vector3(1e200, 1e200, 1e200);
  Check(f.Select(2, Budget(1, 40, 160)).frame_ids[0] == 1,
        "far points must avoid NaN ranking");
}
void SharedNeighborhood() {
  Fixture f(4, 4);
  f.frames[0].pose.translation.x() = -1;
  f.frames[1].pose.translation.x() = -2;
  f.Observe(0, 0, 2);
  f.Observe(1, 0, 1);
  f.Observe(1, 2, 1);  // A different raw ID resolves to the same point.
  f.Observe(3, 3, 1);  // No corresponding reference point.
  std::vector<const StereoFrame*> frames;
  for (const auto& frame : f.frames) frames.push_back(&frame);
  const auto reference = [&](int id) -> std::optional<NeighborhoodReference> {
    if (id == 3) return {};
    const int canonical = id == 2 ? 0 : id;
    return NeighborhoodReference{canonical, f.points[canonical].position,
                                 Vector3::Zero()};
  };
  const auto covis = RankKeyframeNeighborhood(
      frames, 5, LocalBaNeighborhood::kCovisibility, reference, true);
  Check(covis.ranked_ids == std::vector<int>({0, 1}) &&
            covis.scanned_observations == 5 && !covis.scan_truncated,
        "shared scorer lost canonical overlap or world-ray baseline");
  const auto fallback = RankKeyframeNeighborhood(
      frames, 3, LocalBaNeighborhood::kTemporal, reference, false);
  Check(fallback.ranked_ids == std::vector<int>({3, 2, 1, 0}) &&
            fallback.scanned_observations == 3 && fallback.scan_truncated,
        "shared scorer lost bounded recency fallback");
  const auto restricted = RankKeyframeNeighborhood(
      frames, 2, LocalBaNeighborhood::kCovisibility, reference, true);
  Check(restricted.ranked_ids == std::vector<int>({1}) &&
            restricted.scanned_observations == 2 && restricted.scan_truncated,
        "shared scorer did not scan newest-first within its hard limit");
  f.Observe(1, 1, 1);
  const auto baseline = RankKeyframeNeighborhood(
      frames, 6, LocalBaNeighborhood::kCovisibility, reference, true);
  Check(baseline.ranked_ids == std::vector<int>({1, 0}),
        "shared scorer did not break overlap ties by world-ray baseline");
}
void AllocationAndConnectivity() {
  Fixture f(3, 80);
  for (int i = 0; i < 3; ++i) f.Observe(i, 0, 40);
  auto no_fixed = f.Select(2, Budget(0, 80, 100));
  Check(no_fixed.statistics.active_scans == 80 &&
            no_fixed.statistics.candidate_frames == 0 &&
            no_fixed.statistics.no_historical_constraint && no_fixed.usable,
        "fixed=0 should give full active allowance and usable fallback");
  Fixture no_history(2, 80);
  for (int i = 0; i < 2; ++i) no_history.Observe(i, 0, 80);
  Check(no_history.Select(2, Budget(8, 80, 100)).statistics.active_scans == 100,
        "empty history must grant full allowance before collection");
  f.frames[0].observations.clear();
  f.Observe(0, 40, 40);
  auto unmatched = f.Select(2, Budget(1, 80, 100));
  Check(unmatched.statistics.active_scans == 75 &&
            unmatched.statistics.historical_scans == 0 &&
            unmatched.statistics.no_historical_constraint &&
            unmatched.active_begin == 0 && unmatched.data.fixed_count == 1,
        "no match must not refill active budget or fake history");
  f.frames[0].observations.clear();
  f.Observe(0, 0, 40);
  f.frames[2].observations.clear();
  f.Observe(2, 40, 40);
  Check(f.Select(2, Budget(1, 80, 200)).active_begin == 0,
        "anchor-only points cannot connect free activity");
  // A free observation beyond the activity scan is not a shared selected point.
  f.frames[2].observations.insert(f.frames[2].observations.end(),
                                  f.frames[1].observations.begin(),
                                  f.frames[1].observations.end());
  Check(f.Select(2, Budget(1, 80, 100)).active_begin == 0,
        "unscanned free observations leaked into candidate scoring");
}
void UnusedActiveBudget() {
  Fixture f(3, 80);
  f.Observe(0, 40, 40);
  f.Observe(0, 0, 40);
  for (int i : {1, 2}) f.Observe(i, 0, 40);
  for (auto mode :
       {LocalBaNeighborhood::kTemporal, LocalBaNeighborhood::kCovisibility}) {
    const auto s = f.Select(2, Budget(1, 80, 160, mode));
    Check(s.statistics.active_scans == 80 &&
              s.statistics.historical_scans == 80 &&
              s.statistics.scanned_observations == 160,
          "unused active scan allowance must reach shared history");
    Check(s.usable && s.statistics.points == 40 &&
              s.statistics.historical_observations == 40 &&
              s.statistics.historical_shared_points == 40 &&
              !s.statistics.no_historical_constraint &&
              s.frame_ids == std::vector<int>({0, 1, 2}) &&
              s.active_begin == 1 && s.data.fixed_count == 2,
          "reclaimed scans must retain the historical boundary");
    for (size_t i = 0; i < s.frame_ids.size(); ++i)
      for (size_t j = 0; j < s.data.features[i].size(); ++j) {
        const auto& feature = s.data.features[i][j];
        Check(s.observation_indices[i][j] == j + (i == 0 ? 40 : 0) &&
                  s.point_ids.at(feature.first) == feature.second.point &&
                  f.frames[s.frame_ids[i]]
                          .observations.at(s.observation_indices[i][j])
                          .point == feature.second.point,
              "reclaimed history lost observation or compact point binding");
      }
  }
}
void PointCap() {
  Fixture f(3, 80);
  for (int i = 0; i < 3; ++i) f.Observe(i, 0, 80);
  const auto s = f.Select(2, Budget(1, 30, 400));
  Check(
      s.usable && s.point_ids.size() == 30 && s.point_ids.front() == 0 &&
          s.point_ids.back() == 29 && s.statistics.points == 30 &&
          s.statistics.observations == 90 && s.statistics.active_scans == 160 &&
          s.statistics.historical_scans == 80 &&
          s.statistics.historical_shared_points == 30,
      "point cap must preserve selected shared slots without hiding scan cost");
}
void EmptyHistoricalSlots() {
  Fixture f(4, 140);
  f.Observe(0, 40, 100);
  f.Observe(0, 0, 40);
  for (int i : {1, 2, 3}) f.Observe(i, 0, 40);
  auto s = f.Select(2, Budget(2, 40, 160));
  Check(
      s.frame_ids == std::vector<int>({1, 2, 3}) && s.active_begin == 1 &&
          s.data.fixed_count == 2 && s.statistics.candidate_scans == 180 &&
          s.statistics.historical_scans == 80 &&
          s.statistics.historical_observations == 40 &&
          s.statistics.historical_shared_points == 40 &&
          s.statistics.fixed_frames == 1,
      "nonmatching history reads must consume budget and empty slots compact");
  f.frames[1].observations = f.frames[0].observations;
  auto empty = f.Select(2, Budget(2, 40, 160));
  Check(
      empty.active_begin == 0 && empty.data.fixed_count == 1 &&
          empty.statistics.historical_scans == 80 &&
          empty.statistics.historical_observations == 0 &&
          empty.statistics.no_historical_constraint &&
          empty.statistics.active_scans == 80,
      "positive scores with no retained history must downgrade without refill");
}
void ScanBounds() {
  Fixture f(70, 40);
  for (int i = 0; i < 70; ++i) f.Observe(i, 0, 40);
  for (int i = 0; i < 68; ++i)
    f.frames[i].observations.assign(1000, Observation{0, {0, 0}, 0, 0});
  const auto s = f.Select(2, Budget(2, 40, 120));
  Check(s.statistics.candidate_frames == 64 &&
            s.statistics.candidate_scans == 24000 &&
            s.statistics.candidate_scan_truncated &&
            s.statistics.historical_scans == 40 &&
            s.statistics.historical_observations == 2 &&
            s.statistics.historical_shared_points == 1 &&
            s.statistics.scanned_observations == 120 &&
            s.frame_ids == std::vector<int>({66, 67, 68, 69}),
        "duplicate scans escaped caps, unique score, or chronological "
        "compaction");
  for (int i = 0; i < 68; ++i)
    f.frames[i].observations.assign(1000, Observation{-1, {0, 0}, 0, 0});
  auto invalid = f.Select(2, Budget(2, 40, 120));
  Check(
      invalid.statistics.candidate_scans == 24000 && invalid.active_begin == 0,
      "invalid scans escaped hard scoring budget");
  Fixture fair(4, 40);
  fair.Observe(0, 0, 40);
  fair.frames[1].observations.assign(24000, Observation{-1, {0, 0}, 0, 0});
  fair.Observe(2, 0, 40);
  fair.Observe(3, 0, 40);
  Check(fair.Select(2, Budget(1, 40, 160)).frame_ids[0] == 0,
        "prolific recent candidate hid older positive candidate");
  for (int i : {2, 3})
    fair.frames[i].observations.assign(1000, Observation{-1, {0, 0}, 0, 0});
  auto invalid_activity = fair.Select(2, Budget(1, 40, 120));
  Check(invalid_activity.statistics.active_scans == 90 &&
            invalid_activity.statistics.observations == 0 &&
            invalid_activity.statistics.skipped,
        "invalid activity must consume its allowance");
}
void ExactMerge() {
  Fixture f(5, 140);
  f.keys = {0, 2, 3, 4};
  for (int i : {0, 3, 4}) {
    f.frames[i].observations.push_back({-1, {0, 0}, 0, 0});
    f.Observe(i, 100, 40);
    f.frames[i].observations.push_back(f.frames[i].observations[1]);
  }
  const auto before = f.frames;
  const auto original_points = f.points;
  auto s = f.Select(2, Budget(1, 40, 200));
  Check(s.frame_ids == std::vector<int>({0, 3, 4}) && s.active_begin == 1 &&
            s.data.fixed_count == 2 && s.point_ids.front() == 100 &&
            s.point_ids.back() == 139,
        "noncontinuous global frame/point mapping");
  for (size_t i = 0; i < s.frame_ids.size(); ++i)
    for (size_t j = 0; j < s.data.features[i].size(); ++j)
      Check(s.observation_indices[i][j] == j + 1 &&
                s.point_ids[s.data.features[i][j].first] ==
                    s.data.features[i][j].second.point,
            "original observation ordinal or compact point mapping");
  for (size_t i = 0; i < f.frames.size(); ++i)
    Check(f.frames[i].observations.size() == before[i].observations.size() &&
              f.frames[i].pose.translation == before[i].pose.translation,
          "selection mutated source frames");
  for (size_t i = 0; i < f.points.size(); ++i)
    Check(f.points[i].position == original_points[i].position,
          "selection mutated source points");
  for (auto& pose : s.data.poses) pose.translation.x() += .1;
  s.data.positions[0].x() += .2;
  WindowBundleResult result;
  result.usable = true;
  result.keep_mask.resize(3);
  result.keep_mask[0][100] = 0;
  result.keep_mask[2][100] = 0;
  Check(MergeLocalBundle(s, result, f.frames, f.points), "merge lost changes");
  Check(
      f.frames[0].pose.translation == before[0].pose.translation &&
          f.frames[0].observations.size() == 42 &&
          f.frames[2].pose.translation == before[2].pose.translation &&
          f.frames[3].pose.translation.x() == .1 &&
          f.frames[4].pose.translation.x() == .1 &&
          f.frames[4].observations.size() == 41 &&
          f.frames[4].observations.front().point == -1 &&
          f.frames[4].observations.back().point == 100 &&
          f.points[100].position.x() ==
              original_points[100].position.x() + .2 &&
          f.points[99].position == original_points[99].position,
      "merge updated history/unselected state or removed unselected duplicate");
}
void Validation() {
  Fixture f(3, 40);
  for (int i = 0; i < 3; ++i) f.Observe(i, 0, 40);
  for (int i = 0; i < 6; ++i) {
    auto b = Budget(1, 40, 160);
    int window = 2;
    bool dense = false;
    if (i == 0) b.fixed_frames = -1;
    if (i == 1) b.max_points = 29;
    if (i == 2) b.max_observations = 59;
    if (i == 3) b.neighborhood = static_cast<LocalBaNeighborhood>(99);
    if (i == 4) dense = true;
    if (i == 5) window = 1;
    bool rejected = false;
    try {
      SelectLocalBundle(f.frames, f.points, f.keys, window, b, dense);
    } catch (const std::invalid_argument&) {
      rejected = true;
    }
    Check(rejected, "invalid budget/mode/dense accepted");
  }
  f.keys.back() = 50;
  bool rejected = false;
  try {
    f.Select(2, Budget(1, 40, 160));
  } catch (const std::invalid_argument&) {
    rejected = true;
  }
  Check(rejected, "invalid active frame accepted");
}
}  // namespace
int main() {
  try {
    Starvation();
    Ranking();
    SharedNeighborhood();
    AllocationAndConnectivity();
    UnusedActiveBudget();
    PointCap();
    EmptyHistoricalSlots();
    ScanBounds();
    ExactMerge();
    Validation();
    NeighborhoodSolverChecks();
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
