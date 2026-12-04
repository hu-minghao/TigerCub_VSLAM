#include <algorithm>
#include <iostream>
#include <stdexcept>

#include "extras/vslam_keyframe_localization/local_bundle_budget.h"
#include "extras/vslam_keyframe_localization/stereo_factor_factory.h"
#include "extras/vslam_keyframe_localization/stereo_joint.h"
#include "extras/vslam_keyframe_localization/stereo_pipeline_config.h"
using namespace keyframe;
namespace {
void Check(bool b, const char* m) {
  if (!b) throw std::runtime_error(m);
}
// The default background window must keep shared historical boundary residuals.
void DefaultBoundaryCoverage() {
  std::vector<Landmark> points(1200);
  for (int j = 0; j < 1200; ++j)
    points[j].position = Vector3((j % 40) * .01, (j / 40) * .01, 4);
  std::vector<StereoFrame> frames(18);
  std::vector<int> keys;
  for (int i = 0; i < 18; ++i) {
    keys.push_back(i);
    frames[i].id = i;
    frames[i].keyframe = true;
    for (int j = 0; j < 1200; ++j)
      frames[i].observations.push_back({j, {320, 240}, 310, 240});
  }
  const LocalBaBudget budget;
  const auto selected = SelectLocalBundle(frames, points, keys, 10, budget);
  Check(selected.usable && selected.active_begin == 8 &&
            selected.data.fixed_count == 9 && selected.frame_ids == keys &&
            selected.statistics.active_frames == 10 &&
            selected.statistics.fixed_frames == 8 &&
            selected.statistics.ordinary_frames == 0,
        "default active/fixed window selection");
  size_t historical = 0;
  for (size_t i = 0; i < 8; ++i) historical += selected.data.features[i].size();
  std::cout << "default BA retained=" << selected.statistics.observations
            << " scanned=" << selected.statistics.scanned_observations
            << " historical=" << historical << '\n';
  Check(historical == 9600,
        "default budget starves selected historical fixed-frame residuals");
  Check(selected.statistics.observations == 21600 &&
            selected.statistics.scanned_observations == 21600 &&
            selected.statistics.scanned_observations <=
                static_cast<size_t>(budget.max_observations) &&
            selected.point_ids.size() == 1200 &&
            selected.data.positions.size() == 1200 &&
            selected.statistics.points == 1200 &&
            selected.statistics.scanned_frames == 18,
        "default shared-point coverage and scan bound");
  for (size_t i = 0; i < 18; ++i) {
    Check(selected.data.features[i].size() == 1200 &&
              selected.observation_indices[i].size() == 1200,
          "selected frame lost shared observations");
    for (size_t j = 0; j < 1200; ++j) {
      const auto& feature = selected.data.features[i][j];
      Check(
          selected.observation_indices[i][j] == j && feature.first >= 0 &&
              static_cast<size_t>(feature.first) < selected.point_ids.size() &&
              selected.point_ids[feature.first] == static_cast<int>(j) &&
              feature.second.point == static_cast<int>(j),
          "default compact point/observation index mapping");
    }
  }
}
void BoundedSelection() {
  Camera camera{200, 200, 320, 240, .2};
  std::vector<Landmark> points(100100);
  for (int j = 0; j < 40; ++j)
    points[100000 + j].position =
        Vector3((j % 8 - 4) * .12, (j / 8 - 2) * .13, 3 + .03 * j);
  std::vector<StereoFrame> frames(100);
  std::vector<int> keys;
  for (int i = 0; i < 100; ++i) {
    keys.push_back(i);
    auto& f = frames[i];
    f.id = i;
    f.keyframe = true;
    f.pose.translation.x() = .001 * i;
    for (int j = 0; j < 40; ++j) {
      auto p = f.pose.Transform(points[100000 + j].position);
      float u = camera.fx * p.x() / p.z() + camera.cx;
      float v = camera.fy * p.y() / p.z() + camera.cy;
      f.observations.push_back({100000 + j,
                                {u, v},
                                float(u - camera.fx * camera.baseline / p.z()),
                                v});
    }
  }
  frames[99].observations.push_back(frames[99].observations.front());
  LocalBaBudget budget{2, 30, 90};
  auto selected = SelectLocalBundle(frames, points, keys, 3, budget);
  Check(selected.frame_ids.size() == 5 && selected.active_begin == 2 &&
            selected.data.fixed_count == 3,
        "active/fixed frame budget");
  Check(selected.point_ids.size() == 30 &&
            selected.statistics.observations <= 90 &&
            selected.statistics.scanned_observations <= 90 &&
            selected.statistics.scanned_frames == 5,
        "point/observation/scan cap");
  Check(selected.point_ids.front() == 100000 &&
            selected.data.positions.size() == 30 &&
            selected.data.poses.size() == 5,
        "global ID compact mapping");
  const auto untouched = frames[99].observations.back();
  const auto duplicate_before = std::count_if(
      frames[99].observations.begin(), frames[99].observations.end(),
      [](const Observation& o) { return o.point == 100000; });
  selected.data.positions[0].x() += .1;
  WindowBundleResult result;
  result.usable = true;
  result.keep_mask.resize(5);
  result.keep_mask.back()[100000] = 0;
  Check(MergeLocalBundle(selected, result, frames, points),
        "bounded merge no change");
  Check(std::count_if(frames[99].observations.begin(),
                      frames[99].observations.end(),
                      [](const Observation& o) { return o.point == 100000; }) ==
            duplicate_before - 1,
        "unselected duplicate observation was pruned");
  Check(points[100000].position.x() == selected.data.positions[0].x() &&
            frames[99].observations.back().point == untouched.point,
        "global merge or unselected mask corrupted");
  // Inline and dense production entry points solve only compact staged
  // geometry.
  StereoOptimizer optimizer(camera);
  JointStereoOptimizer joint(camera);
  for (bool dense : {false, true}) {
    auto local_frames = frames;
    auto local_points = points;
    for (int i = 0; i < 5; ++i) {
      auto ordinary = frames.back();
      ordinary.id = 100 + i;
      ordinary.keyframe = false;
      ordinary.anchor = 99;
      local_frames.push_back(ordinary);
    }
    local_frames[99].pose.translation.x() += .02;
    LocalBaBudget local_budget{2, 30, 240};
    auto compact = SelectLocalBundle(local_frames, local_points, keys, 3,
                                     local_budget, dense);
    Check(compact.usable && compact.statistics.active_frames == 3 &&
              compact.statistics.fixed_frames == 2 &&
              compact.statistics.ordinary_frames == (dense ? 3u : 0u) &&
              compact.frame_ids.size() == (dense ? 8u : 5u),
          "dense active KF/ordinary selection");
    const auto saved = local_frames[99].observations.back();
    LocalBaStatistics stats;
    BundleTiming timing;
    optimizer.BundleLocal(local_frames, local_points, keys, 3, 3, local_budget,
                          dense ? &joint : nullptr, {}, &timing, &stats);
    Check(stats.points <= 30 && stats.observations <= 240 &&
              stats.scanned_observations <= 240 && stats.iterations == 3 &&
              !stats.skipped,
          "inline/dense solve budget");
    Check(local_frames[99].observations.back().point == saved.point &&
              local_frames[99].observations.back().pixel == saved.pixel &&
              local_frames[99].observations.back().binding == saved.binding,
          "unselected observation or binding changed during staged solve");
    Check(local_frames[0].pose.translation == frames[0].pose.translation,
          "unselected historical pose changed");
  }
  // Invalid and duplicate candidate scans must consume the same hard scan cap.
  for (auto& f : frames)
    f.observations.assign(1000, Observation{-1, {0, 0}, -1});
  auto unusable = SelectLocalBundle(frames, points, keys, 3, budget);
  Check(!unusable.usable && unusable.statistics.scanned_observations == 90,
        "invalid groups escaped scan budget");
}
}  // namespace
int main() {
  try {
    DefaultBoundaryCoverage();
    BoundedSelection();
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
