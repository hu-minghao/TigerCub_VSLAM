# Local Mapping M2-A Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development to implement task-by-task. User explicitly requested “开始M2” after the statistics-first description; execute this bounded diagnostic stage without reopening permission for routine implementation choices.

**Goal:** Record honest point provenance, model-aware stereo uncertainty and lifecycle support suggestions without changing estimation.
**Architecture:** Owner-held LandmarkManager appends immutable birth records atomically with point promotion. One final reporting pass derives support/alias groups and conditional stereo quality; no online quality scan or new persistent observer index.
**Tech Stack:** C++17, existing Eigen/Ceres/OpenCV, CMake.
**Spec:** docs/superpowers/specs/2026-11-18-local-mapping-m2-statistics-design.md (builder check: experiments/local-mapping-m2-261118/builder-check.md).

## Global Constraints

- M2-A statistics only. No point removal, membership/threshold/BA policy, image/Reader, RNG or thread changes. M2-B remains separate.
- Raw negative z may be valid; positive measured ray ranges and real models govern visibility. Rectified DOF3/raw DOF4/mono DOF2; no synthetic right v information.
- Numeric information eigenvalue ratio1e-12; weak relative sigma0.25 is reporting only; confirmed means at least2 distinct KF supports, not good depth.
- Birth provenance is unknown after archive import; no guessed alias/visibility/birth facts. Explicit current-session fusion resolver, canonical support union deduplicated per frame.
- No whole-history scan in live frame processing. Metadata snapshot and full quality scan occur once offline, before completed run summary/finished hook; cancellation/errors must preserve incomplete state.
- Functional cpp≤500 lines. Register all new sources/headers/tests in build and format lists. Format→format-check→build→focused tests, final192+new tests and full MH/raw comparisons. Existing isolated worktree, no pushes.

## Review Focus

- Failed seed/allocation/cancellation leaves origin size and formal points in lockstep.
- Single bad reference/large residual does not retire a point or hide later eligible KF.
- Alias chains with coincident XYZ, canonical union with duplicate observations, and imported unknown alias history stay distinct.
- Final report sees final refined observations and precedes completed manifest/GUI finished publication; no owner reentry inside legacy writer.
- Diagnostics mean no guaranteed exact trajectory with async BA; independently compare deterministic BA-off old/new outputs and report actual live online/final ATE.

### Task 1: pure conditional stereo quality

**Files:** new src/extras/vslam_keyframe_localization/landmark_quality.{h,cpp}, tests/keyframe_landmark_quality_test.cpp, CMakeLists.txt, cmake/Extras.cmake, tests/CMakeLists.txt.
**Produces:** enum LandmarkQualityReason (available, unknown_birth, no_reference, no_inlier_reference, monocular, invalid_measurement, invalid_geometry, nonpositive_range, degenerate, nonfinite); struct LandmarkQuality {reason; int dof; double distance,sigma,relative_sigma,parallax_radians,squared_error,chi_square_threshold; bool inlier,weak_depth; bool available()const;}; LandmarkQuality EvaluateLandmarkQuality(const StereoFactorFactory&,const Observation&,const Vector3& point_left); const char* LandmarkQualityReasonName(...).

- [ ] Write RED tests: independent rectified disparity oracle sigma_z=z²/(fx*b)*sqrt(sigma_uL²+sigma_uR²)/weight; noise×2, baseline×2, distance growth; anisotropic/correlated noise oracle using independent finite-difference inverse mapping or independently assembled projection Jacobian.
- [ ] Test actual Kannala–Brandt rear-bearing plus mixed models, monocular, degenerate/very-far geometry, invalid binding/nonfinite/wrong measured-ray direction. All unavailable values must have reason, never bogus zero precision. Single large residual retains conditional covariance but inlier=false and never affects map.
- [ ] Implement using bound factory.ValidMeasurement/MakeCost, zero pose/local point with point-only Jacobian and existing sensor whitening. Confirm parameter blocks6/3; actual rectified cost always has3 rows (mono third row zero), raw has2/4; independent DOF remains2/3/4 and mono only uses first2 informative rows. Raw checks measured-ray positive dot in both cameras; no z gate. H=JᵀJ eigen condition and solve, gradients per spec; no robust posterior claim.
- [ ] Format/check/build and `cmake -E chdir build ctest -R '^extra_landmark_quality$' --output-on-failure`; report RED/GREEN and concrete tests.

### Task 2: immutable origin manager and atomic owner promotion

**Files:** new landmark_manager.{h,cpp}; local_mapping_backend.{h,cpp}, local_mapping_lifecycle.cpp; new tests/keyframe_landmark_origins_test.cpp and necessary fixture; CMake lists.
**Produces:** enum LandmarkSource {kRectifiedStereoSeed,kRawStereoSeed,kArchiveUnknown}; struct LandmarkOrigin {source; int birth_keyframe=-1; std::array<double,3> point_left; Observation measurement;}; struct LandmarkOriginSnapshot {std::vector<LandmarkOrigin> origins; size_t retained_capacity_bytes=0;}; owner `LandmarkOriginSnapshot LandmarkOrigins() const` returns by value under normal thread/reentry/fence checks.

LandmarkManager owns vector origins, builder settles encapsulated prepare/reserve/nonallocating install methods. No separate point XYZ/observer store. Capture immutable local seed position and stamped actual observation at promotion; unknown import leaves birth=-1 and no binding. Return source names through `LandmarkSourceName` for Task3. Source derived from bound factory.kind, not guessed calibration class.

- [ ] RED tests: new rectified/raw promoted points have exact birth frame/local position/measurement binding andstable IDs; archive points unknown; origin snapshot copy survives later commits.
- [ ] Integrate Process preparation after Stamp/Validate and before PreparedObservationWrite commit; reserve manager capacity with other append resources; install prepared records without allocation/throws alongside point/frame append. Integrate Import with all unknown records prepared before observation/map installation. BA/legacy changes never rewrite origins.
- [ ] Test rejected/bad/stale/cancelled proposals, allocation failure at origin preparation/reserve, wrong-thread/nested/fenced access, and BA/legacy mutation preserving origins. Assert formal map/observations/origins consistent on all paths. Reuse relevant M1 failure-injection patterns, no whole-map cloning.
- [ ] Format/check/build, focused origins+M1 owner tests; report exact failure paths and nonallocating install proof.

### Task 3: final lifecycle/quality report and production wiring

**Files:** new landmark_quality_report.h/.cpp plus landmark_quality_output.cpp if split needed; euroc_pipeline_finish.cpp; tests/keyframe_landmark_report_test.cpp and tests/keyframe_landmark_pipeline_test.cpp; README; CMake lists.
**Consumes:** Task1 LandmarkQuality API and Task2 LandmarkOriginSnapshot, StereoFactorFactory, final formal frames/points, explicit resolver and checkpoint. No callback into owner while legacy writer active.
**Produces:** `WriteLandmarkQualityReport(output, profile, origins_snapshot, frames, points, factory, canonicalize, checkpoint)` (signature use constrefs/value callbacks consistently). Report schemas in README. New file writers main/owner thread only.

- [ ] RED pure report tests: ordinary support excluded from KF count; duplicate raw/canonical matches in a frame countonce; alias chain transitive closure and union supports; coincident XYZ without alias remains distinct; invalid IDs/cycles reject; unknown import preserved; candidate/confirmed independent of weak depth; unobserved != alias. Cancel callback is honored during scans/evaluation and output errors propagate.
- [ ] Implement O(frames+observations+points) relation aggregation with raw and canonical last-seen counters; no per-point full-frame scans. Normalize explicit resolver graph once, validate range/cycles, checkpoint every frame and64 quality evaluations/point rows. Capture earliest eligible inlier stereo KF for canonical current quality; bad earlier candidates allow later ones. Final distributions count canonical current quality once, birth quality per raw slot.
- [ ] Always landmark_quality.json: completed/schema/mode statistics_only/maintenance false/context; counts by source/hint/reason, birth/raw and current/canonical histogram bins per spec, scan/evaluation and memory payload/capacity counters, diagnostics_ms. Profile CSV one raw slot row: point,canonical,source,birth KF,raw/canonical first/last/distinct frame/KF supports,hint,birth/final quality fields andreference frame. Unavailable numeric data blank/null, never NaN. Flush/check all errors. Builder settles exact field spelling once in tests/README.
- [ ] Before final legacy writer in FinishEurocPipeline, obtain origin snapshot once after BA finish. Pass snapshot by constref into FinishOwnedMap additional argument. After final trajectory writing but before seconds/summary/finished, construct one bound factory and call reporter with final map and pure existing historical→async→global resolver composition; no owner reentry or observation-index mutation. Keep original hooks/output behavior except new preceding diagnostics.
- [ ] Production tests for rectified/raw/profileon/off, distinct actualKB/rear geometry fixtures, final summary matching owner/M1index/archive counts, immutable birth after refinement, unknown replay; finished hook can read completed artifact. BA-off old/new deterministic comparison in root validation. Failure/cancel before new report completion leaves run manifest pendingfalse.
- [ ] Format/check/build focused report/pipeline and existing GUI controls/raw/reader/owner/BA tests; report production callpath and semantics. No extra CLI mode or replacement pipeline.

### Task 4: independent review and retained full-sequence acceptance

- [ ] Independent task gates and broad final review, fix load-bearing findings.
- [ ] Required full format/check/build and all registered tests; reuse existing MH/rawGUI full runner/evaluator, retain pre-M2 binaries from build before code change. Single product factor: diagnostics only.
- [ ] Deterministic BA-off old/new outputs compare exact timestamps/poses/observations/archive bytes (session/hash fields may differ; document identity handling), full MH/raw count/quality output validity and no missing frames. Live async accuracy reported separately without claiming exact equality.
- [ ] Record frontend mean/P95/max and read source/wait unchanged; account new end-of-run diagnostics_ms in elapsed. Report unsupported/weak counts, alias provenance limitation, new source/record memory overhead.
- [ ] Update task_plan/findings/progress/acceptance and original M1–M5 matrix. Mark M2-A done, M2-B not enabled (invalid-point maintenance, lifetimes, thresholds/online state transitions pending). Local checkpoint, no push.

Self-review: Tasks1/2 establish exact APIs for Task3; source/build lists shared so sequential builds. No numeric hint changes estimator; covariance is conditional and unknown birth never reconstructed. Explicit alias input and final writer boundary resolve audit risks; all five Review Focus items have owned tests. User's existing statistics-first authorization and chosen implementer delegation apply.
