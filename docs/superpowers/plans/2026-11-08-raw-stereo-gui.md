# Raw Stereo GUI Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [x]`) syntax for tracking.

**Goal:** 原始鱼眼复用针孔Qt可视化和播放控制，支持安全的位姿/全量点云保存。

**Architecture:** 给运行时MapBundle保留不可变标定几何，贯通暂停/完成时的快照；控制器按能力安装hook，窗口沿用布局并禁用raw不支持的描述子地图/最终joint。原始前端、投影与普通BA算法保持不变。

**Tech Stack:** C++17, Qt5 Widgets, OpenCV, Eigen/Ceres, existing CMake3.16.

**Spec:** ../specs/2026-11-08-raw-stereo-gui-design.md; user accepted recommended scope and requires pinhole-consistent visualization.

## Global Constraints

- Preserve uncommitted S2 and its frozen records. No raw image remap, projection/factor/BA algorithm or map ownership rewrite; unsupported raw estimator config stays rejected.
- Same Qt layout/widget IDs/control semantics and starts-paused behavior for both modes. Raw original left/right pixels and true right_y, physical_cam0 poses, missing reference=N/A. Full pose/cloud export uses all points, never display sample.
- Raw descriptor export/BoW and interactive final joint remain unavailable with explicit UI/API guards; ordinary local/background/global BA remain supported. No persistent map format upgrade or raw archive activation.
- C++17 Google/.clang-format; functional cpp<500lines. Split current638line window by refresh/export responsibilities, preserve existing behavior. Register all new source/header/test paths in CMake source/format manifests.
- Every batch format→format-check→build-j2→focused CTest. CTest3.16 use cmake -E chdir build ctest, not --test-dir. Final fullsuite includes MH01 once; raw full1927 GUI replay additionally. Metrics descriptive only.
- Sequential product writer; read-only reviewers. Immutable task working-tree snapshots because S2 is uncommitted. No commits/push/merge unless separately requested. Results results/raw-gui-261108, records experiments/raw-gui-261108.

## Review Focus

1. Raw paused/final capture includes complete poses/points and bound physical geometry; descriptor export/BoW rejects before any IO even if called directly.
2. Raw controller never installs final-joint decision hook or hangs after ordinary global BA; shared config validator runs before worker starts.
3. Raw images/endpoints are displayed unchanged with independent right_y; snapshot cloning/drawing cannot mutate LK inputs; physical pose orientation is not rectified twice.
4. Restart/cancel while paused or optimization active releases capture waiters and clears stale map/snapshot/generation; UI capabilities agree with direct APIs.
5. Rectified paused map capture/save, descriptor-map and explicit joint run/skip retain current behavior after window split.

## Task 1: Calibrated runtime map capture and safe export

**Files:** map_export.h/.cpp; euroc_pipeline.cpp/euroc_pipeline_finish.cpp; tests/keyframe_map_export_test.cpp, keyframe_raw_pipeline_test.cpp, keyframe_pipeline_config_test.cpp; CMake if additional tests necessary.

**Interfaces:** MapBundle append `shared_ptr<const StereoObservationGeometry> geometry={}` (forward declaration). BuildMapBundle append same optional final argument default{}; legacy calls compatible. Production passes shared geometry in all three capture sites. Raw bundles keep complete CaptureTrajectoryPoseRows/points/keyframe_ids/geometry and skip descriptor/vocabulary work. ComputeMapBow/SaveDescriptorMap reject raw model-pixel geometry before reading vocab/creating directory/writing files. SavePosesAndCloud works unchanged using captured rectification (raw I). Raw ProcessEuroc permits model-aware map_ready hook but still rejects wait_final_joint_ba.

- [x] Write/run RED for raw map callback accepted and calibrated, immutable complete poses/points snapshot, physical export, descriptor/BoW rejection before IO. Update old raw map-hook rejection expectation; preserve joint/config rejection.
- [x] Implement snapshot and three production propagation sites; keep main pipeline<500lines by concise unchanged-scope wiring.
- [x] format/check/build; map_export/raw_pipeline/pipeline_config and stereo/factor/worker focused tests. Report command/exits, no full dataset run here.

## Task 2: Shared raw GUI/controller/CLI and Qt interaction regression

**Files:** runtime_controller.h/.cpp, runtime_data.h/.cpp, runtime_feature_view.cpp, runtime_window.cpp; new runtime_window_refresh.cpp and runtime_window_export.cpp; euroc_cli.cpp; tests/keyframe_pipeline_config_test.cpp, keyframe_runtime_model_test.cpp; new tests/keyframe_raw_runtime_test.cpp (optional small fixture header); three CMake manifests.

**Interfaces:** RuntimeController readonly `StereoImageMode imageMode() const` from constconfig. Validate controller with shared ValidateStereoPipelineConfig before worker starts. map_ready installed both modes; wait_final_joint_ba only rectified. RunFinalJointBa raw throws invalid_argument before mutation; descriptor save guarded by mode and MapBundle. Existing CurrentMap/RequestCurrentMap use model-aware snapshots in both modes. RuntimeSnapshot append image_mode defaultrectified; RuntimeRecorder stores selected mode at Start and copies mode/exposure along with cloned image buffers. FeatureView mode-correct tooltip/labels; same drawing code handles true right_y. Window raw save_poses enabled at same boundaries, save_map/finaljoint disabled with reasons; ordinary globalBA ends automatically. CLI remove raw-only no-gui enforcement/extra flag, retain all raw unsupported configuration validation. No estimator-specific controls added.

- [x] Write/run RED proving raw controller no longer rejected, starts paused/steps, true raw image+feature display and map export capability; old invalid GUI test replaced with config-before-thread rejection. CLI raw --gui withoutdataset must reach ordinary invalidconfiguration, not raw nogui guard (no actual second QApplication).
- [x] Implement controller/snapshot/CLI and split window: move Refresh+PhaseName/Value to refresh cpp, destructor/save methods+MapSaveState to export cpp; keep label/layout constructor/main entry in windowcpp, allcpp<500.
- [x] Add always-registered Qt offscreen synthetic raw runtime test. Optional args dataset/output/maxframes allow root fullreal run with same executable. Exercise run/pause/single-step/speed/restart, snapshot original pixel equality/poseframe, independent right_y, paused/final full map capture and SavePosesAndCloud, disabled descriptor/joint UI/API, normal finish without joint wait and completed manifest. Capture screenshot to output/runtime.png. Include short ordinary globalBA case and deterministic headless comparison with BA off if numeric comparison needed. No new precision thresholds.
- [x] format/check/build; new raw runtime, existing runtime_model/map_export/pipeline_config/raw_pipeline and actual MH runtime_controls/joint flow tests; report warnings/failures honestly. No fullsuite until finaltask.

## Task 3: Final verification and delivery

**Files:** experiments/raw-gui-261108/{task_plan,findings,progress,results,source-manifest}.md/json, plan.

- [x] Freeze current source/binary identity relative to captured S2 worktree; independent whole-change review (task snapshot diffs, not HEAD which includes prior S2). Resolve blocking findings with targeted RED→GREEN.
- [x] Finalformat/check/fullbuild/fullCTest (actual registered count, includesMH01+existing GUI controls; reuse MHsequence). Full raw1927 through Qt runtimewindow/controller at speed0 with interaction prefix/restart, screenshot and functional output/state/geometry/EOF checks. No timing/accuracy gate or raw descriptor/joint activation.
- [x] Inspect screenshot, source hash equality after tests, file sizes/diffcheck, record command flags/results/failed fixtures/skills/knownlimits. Provide MH/raw --gui launchcommands. Keep managed worktree/uncommitted changes; no automatic push/commit.

## Self-review

Snapshot raw guard and controller raw capability change are dependent: Task1 changes raw map_ready acceptance and captures geometry; Task2 consumes it. Both share pipeline_config test/CMake; sequential writers. Task2 forbids finaljoint while Task1 retains direct hook rejection, consistent. Geometry snapshot in memory does not change legacy archive schema. File split explicitly meets500line requirement, preserves object IDs and old tests. Whole-interface tests include fallback raw pinhole domain and physical raw frame; existing source supports model projection independently. User approved same existingUI plus safe poses/cloud save, with explicit descriptor/joint exceptions; no further execution method/scope approval needed.
