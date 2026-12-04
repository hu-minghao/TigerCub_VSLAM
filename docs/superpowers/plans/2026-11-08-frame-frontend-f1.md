# Frame Frontend F1 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [x]`) syntax for tracking.

**Goal:** Extract the real production frame tracker and publish an independent, measured tracking result before keyframe mapping.

**Architecture:** FrameTracker owns frontend tracking state and composes existing camera-aware algorithms. Quality is read-only and candidate-cohort aware. The pipeline keeps legacy map/BA responsibilities and late GUI output while offering an early tracking callback; F2/F3 migrate those remaining responsibilities later.

**Tech Stack:** C++17, Eigen, Ceres, OpenCV, existing CMake; no new dependencies.

**Spec:** docs/superpowers/specs/2026-11-08-frame-frontend-design.md; original source docs/architecture/VSLAM前后端分离工程设计方案.md section3.

## Global Constraints

- C++17, no new dependencies, functional cpp <=500 lines; register new source/header/tests in root source/format lists and actual targets.
- Preserve raw/rectified algorithm sequence, RNG calls, thresholds, exposure ratios, recovery canonicalization/stamping, anchor fallback, cycle statistics, keyframe decisions, and archive/GUI semantics.
- F1 consumes a read-only live-map view, not a versioned immutable snapshot. Result map_version stays empty; do not substitute session/global_epoch.
- Cache Remember occurs before multiview/BA; relocalizer Remember occurs after BA. Preserve both boundaries.
- Quality is advisory; it must not prune observations, create landmarks, change poses, or alter keyframe policy.
- Early tracking callback is once per successful frame (first after initialization, others before mapping); Lost precedes failure propagation. Legacy GUI/online CSV remain after mapping.
- Format → format-check → build -j2 → relevant tests; final full CTest uses cmake -E chdir build ctest --output-on-failure (CMake3.16).
- Do not commit implementation automatically; local baseline and design commits are controller-owned. No pushes/worktree changes.

## Review Focus

- Local-map additions cannot inflate main candidate ratio beyond1; alias/landmark changes must not change group cohort identity (Task1/2).
- Empty/invalid statistics are optional; initializing/Lost outcomes never invent confident poses or zero residual evidence (Task1/2).
- Anchor fallback restores both the frame/diagnostics and the quality cohort (Task2).
- Pre-BA patch cache and post-BA relocalizer index see their original observation sets (Task2).
- Operational failure, initialization failure, and unexpected tracking exceptions publish Lost once without callback-exception recursion (Task2).

### Task 1: Read-only TrackingResult and quality contract

**Files:** Create src/extras/vslam_keyframe_localization/tracking_result.h/.cpp, tests/keyframe_tracking_result_test.cpp; modify stereo_factor_factory.h only for const noise accessor if needed, CMakeLists.txt, cmake/Extras.cmake, tests/CMakeLists.txt.

**Interfaces:**
- `enum class TrackingState { kInitializing, kTracking, kDegraded, kLost };`
- `struct TrackingQuality`: int input_observations=0, retained_input_observations=0, final_observations=0, stereo_observations=0, occupied_cells=0; double image_coverage=0; optional<double> inlier_ratio, normalized_rmse, mahalanobis_p95. Input/retained counts refer to a set of ObservationGroupId captured before the latest main pose solve; final counts include any local-map additions.
- `struct TrackingResult`: StereoFrame frame; TrackingQuality quality; TrackingState state=kLost; bool pose_valid=false, relocalized=false; optional<uint64_t> map_version; string reason, calibration_version, noise_version. Calibration/noise identity comes from bound factory (expose const noise accessor if needed); unbound factory handling must be explicit and safe. Frame and observation values are copied; shared bindings remain immutable.
- `std::vector<ObservationGroupId> CaptureTrackingCohort(const StereoFrame&)` returns sorted unique nonzero group IDs from bound observations; reject missing/invalid binding when nonempty. Aliased landmark IDs do not affect cohort identity.
- `TrackingResult DescribeTracking(const StereoFrame&, const std::vector<ObservationGroupId>& input_groups, const std::vector<Landmark>& points, const StereoFactorFactory&, bool success, bool initializing=false, const std::string& failure_reason={})`.
- Input count is unique cohort size; retained count is intersection of final groups with cohort; empty cohort→ratio missing. Grid4x4 bounds use working geometry width/height, finite in-bounds pixels only, coverage=occupied/16. Stereo count is actual valid right coordinate presence under factor kind.
- Residual statistics evaluate existing factory.MakeCost with pose/landmark, no solve/robustloss. Aggregate squared whitened residuals and effective scalar DOF (2 mono,3 rectified stereo,4 raw stereo); normalized_rmse=sqrt(totalSquared/totalDOF). Each group's Mahalanobis norm is sqrt(sum residual²); P95 nearest-rank ceil(.95*N)-1. If any required cost/point/projection is invalid or nonfinite, make both residual statistics absent rather than silently reporting partial evidence; preserve other counts and report reason. No descriptor source mappings needed.
- pose_valid requires success, finite pose with SO(3) rotation (orthogonality/det=1 tolerance1e-6), and baseline support (>=15 final observations ordinary or >=30 valid stereo observations initialization); Lost otherwise. Valid initialization uses kInitializing. Otherwise Degraded if ratio absent or <.5, occupied_cells<4, or residual evidence absent; Tracking otherwise. Relocalized flag follows frame.status==relocalized. Quality is advisory and does not change original frame.status. Unsupported/unbound geometry yields absent spatial/identity evidence and explicit reason; must not invent a map version.

- [x] Write focused tests with independent analytic residual oracle for correlated covariance/patch weight, raw/rectified mono/stereo DOFs, rotated/translating pose, grid edges/out-of-bounds, missing statistics, support/state thresholds, group aliasing, and new local-map groups (retention<=1).
- [x] Run expected RED before implementation and retain exact failure log.
- [x] Implement the interfaces and register all files; no production pipeline changes in Task1.
- [x] Run ordered format/check/build and extra_tracking_result plus observation_noise/factors/model_optimizer relevant regressions.
- [x] Report experiments/frame-frontend-261108/task-1-report.md with commands/exits, RED/GREEN, files/concerns; no commit/subagents.

### Task 2: Production FrameTracker extraction and early result callback

**Files:** Create frame_tracker.h/.cpp, tests/keyframe_frame_tracker_test.cpp and tests/keyframe_tracking_hook_test.cpp (reuse existing raw fixture); modify euroc_pipeline.cpp, runtime_data.h, CMake registrations. Existing tests may be extended only for changed contracts. Avoid rewriting stereo tracking algorithms.

**Interfaces:**
- `struct TrackingFrameInput { int id; int64_t timestamp; const StereoImages& images; const StereoImages& previous; };`
- `struct TrackingMapView { const std::vector<StereoFrame>& history; const std::vector<Landmark>& points; };` It is explicitly a synchronous live read-only view, no version claim.
- `struct FrameTrackingCallbacks { std::function<void(StereoFrame&)> prepare, canonicalize_recovery; bool capture_candidates=false; };` prepare is required for noninitial tracking and runs publisher.Stamp with current exposures. Canonicalize callback calls loops→async→global canonicalizers in baseline order after Recover and before recovered stereo validation.
- `enum class FrameTrackingFailure { kNone, kTrackingAndRecovery, kRecoveryStereo };`
- `struct FrameTrackingOutput { TrackingResult tracking; FrameDiagnostics diagnostics; TemporalCycleStatistics cycle_statistics; int local_map_observations=0; FrameTrackingFailure failure=kNone; std::string error; };`
- `FrameTracker(Camera, const StereoConfig&, FeatureParallelExecutor*, std::shared_ptr<const StereoModelContext> raw_context, std::shared_ptr<const StereoFactorFactory> factory)` owns StereoFrontend, StereoOptimizer, AnchorPatchTracker, RecentMapTracker, Relocalizer, config/factory. Validate production mode/context consistency and preserve exact constructor settings.
- `FrameTrackingOutput Process(const TrackingFrameInput&, const TrackingMapView&, const FrameTrackingCallbacks&, FrontendTelemetry&)`. Extract real pipeline prediction-through-final-stamp (old lines211–295) including all recovery/anchor/local branches. No history/point writes. Firstframe returns pending initializing result (not valid until pipeline Add). Capture input group cohort before each outer optimizer.Track; restore on anchor fallback. DescribeTracking after final local-map stamp uses final frame/pose and latest cohort. Copy cycle_statistics at successful process completion; pipeline accumulates only at its old successful-frame completion boundary.
- `void RememberTrackingCaches(const StereoImages&, const StereoFrame&, FrontendTelemetry&)`: baseline patch/local-map remember in their original pre-BA phase, with stage timing.
- `void RememberRelocalizer(const StereoImages&, const StereoFrame&, FrontendTelemetry&)`: keyframe-only index update in original post-BA phase with timing.
- `int RefineReplayMap(const StereoImages&, StereoFrame&, const std::vector<StereoFrame>&, const std::vector<Landmark>&)` performs old archive local-map refinement then remembers its image; compatibility only.
- Compatibility getters `StereoFrontend& frontend()`, `StereoOptimizer& optimizer()`, `Relocalizer& relocalizer()` preserve pipeline/finish/archive/global correction consumers. Do not expose anchor or local-map state just to reconstruct branch ordering in pipeline.
- Append `std::function<void(const TrackingResult&)> tracking;` to PipelineHooks (include tracking_result.h or safe forward declaration). It runs synchronously; caller copies for asynchronous lifetime. Archive replay does not invent new per-frame tracking results; input/reader failures remain outside this callback contract.

- [x] Write/run RED tests through actual tracker for raw/rectified image sequences, unchanged history/points, copy isolation and failed tracking; ensure existing recovery/anchor/raw cycle/exposure regressions stay covering the extracted path.
- [x] Add production ProcessEuroc hook tests using real synthetic fixtures: initialization callback after>=30 landmarks, ordinary callback before frame.keyframe/Add (use gap1 and verify newgroups not in early result), timestamp/calibration/noise identity, group cohort validity, map_version absent; blank-input initialization Lost before exception; failed nextframe tracking Lost before partial-output exception; legacy hooks.frame still sees postmapping data. Ensure no public algorithm-injection hooks added only for tests.
- [x] Integrate FrameTracker, replace old tracking branch and cache/index calls, retain getter aliases only where existing consumers require. For successful id>0 call tracking hook before keyframe decision. For firstframe call DescribeTracking after successful Add, supportcheck and Stamp; publish once there. If first Add/support fails, publish Lost once then preserve exception.
- [x] Handle typed tracker failures with exact old error text; kTrackingAndRecovery writes partial progress before throw, kRecoveryStereo preserves its old throw path. Catch unexpected Process exceptions only around Process and publish Lost then rethrow; do not catch exceptions thrown by tracking callback and recursively call it.
- [x] Add test for pre-BA cache versus post-BA index phase observation mutation; exercise real cache/index behavior via existing inspect/export or matching interfaces, not source-text search. Add adversarial final new-group cohort and anchor fallback evidence. If a hard-to-force recovery path lacks direct fresh test, explicitly report existing coverage and limitation instead of claiming it covered.
- [x] Run format/check/fullbuild -j2 and relevant new plus raw_frontend/raw_pipeline/raw_runtime/runtime_model/model_optimizer/keyframe/anchor/archive/config tests. Report task-2-report.md; no commit/subagents.

### Task 3: Whole review and functional acceptance

- [x] Independent spec/quality review of full change and phase order/cohort/early callbacks; address material findings with covering tests.
- [x] Final ordered checks and full CTest on frozen source/binaries. Reuse last passing format/build if unchanged; no gratuitous repeats.
- [x] MH01 full and existing raw GUI full functional runs plus existing KITTI quick smoke; verify timestamps/finite valid trajectories and identity. Runtime/accuracy descriptive only, no tuning loop.
- [x] Update experiment/root progress and results; mark F1 complete only if actually accepted, explicitly retain F2/F3 remaining work. New implementation stays uncommitted unless requested later.

**Acceptance:** F1 completed 2026-11-09; 164/164 full CTest, MH01 3682, raw GUI1927 and KITTI100 passed. Source/binary identity unchanged. See experiments/frame-frontend-261108/acceptance.md for exact evidence and coverage limitations. Implementation remains uncommitted as planned; F2/F3 remain deferred.
