# SOFT Stereo Temporal Cycle Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Test whether one independent right-temporal consistency factor improves complete MH01 and KITTI00 fixed-1m RPE.

**Architecture:** A per-frame-pair StereoTemporalCycle caches right-image forward/backward LK results keyed by unique previous point ID. Filter removes inconsistent stereo observations before each online pose-estimation entrance. Disabled mode leaves the old estimation path intact.

**Tech Stack:** C++17, Eigen, OpenCV existing LK, CMake/CTest, existing Ceres backend unchanged.

**Spec:** docs/superpowers/specs/2026-10-20-soft-stereo-cycle-design.md

## Global Constraints

- User approved full design and Sol implementation exception on 2026-10-20; planning/implementation/main review GPT-6.1 Sol, fresh independent review after implementation. No repeat permission gate for the approved scope.
- Isolated /tmp/vslam_soft_cycle_261020 from source snapshot7adc. ROOT and its running R7 experiment stay unchanged.
- C++17; no dependencies; each functional cpp <500 lines; format, format-check, build, related and entire CTest suite required.
- Right LK 21x21 level3 COUNT|EPS(40,.001); 10px margin; forward/backward distance <.6px; measured-right disagreement <.5px. No threshold sweep.
- Do not change GT, calibration, evaluator, frame coverage, losses, pixel values, baseline/features1200/window10/local8/global100 configuration. No scored trajectory smoothing.
- Default flag off; ordered --baseline resets flag; CLI and direct API reject cycle+refine-map before output/data effects.
- Factor8 only, local16 backlog not run. Both full final translation scores must be nonworse versus new same-binary OFF control and retained R5; at least one gain, relative epsilon1e-6. Existing <.1% small-gain replication rule. Max10 factors /3 consecutive ineffective stop. Failure reverts entire new factor.

## Review Focus

- Recovery may reintroduce an ID already rejected; repeated Filter must still reject it (Task1 repeated-call fixture, Task2 actual wiring mutation).
- Invalid data must not partially erase observations or advance counters (Task1 transactional malformed-input test).
- Repeated old IDs must not arbitrarily pick a right track (Task1 duplicate-ID test).
- Nonfinite/failed LK endpoints must not be passed into reverse LK (Task1 occluded and boundary inputs).
- Disabled mode and replay must not claim coverage or consume new LK (Task2 native manifest/default and early-rejection tests).

---

### Task 1: Independent right-temporal gate

**Files:** Create src/extras/vslam_keyframe_localization/stereo_temporal_cycle.h/.cpp and tests/keyframe_temporal_cycle_test.cpp; modify root CMakeLists.txt, cmake/Extras.cmake and tests/CMakeLists.txt to register both source and formatting/test coverage.

**Interfaces:** Produces StereoTemporalCycle(const cv::Mat& previous_right, const cv::Mat& current_right, const std::vector<Observation>& previous); void Filter(std::vector<Observation>& current); const TemporalCycleStatistics& statistics() const. Statistics uint64_t right_tracks_attempted/right_tracks_valid/unassessable_checks/measurement_checks/rejection_events, plus operator+= aggregation. Per-ID cache holds current right coordinate and validity. No test-only public API.

- [ ] Write real textured-image test first: literal shift (2.25,-.25), stereo disparity8; correct correspondence retained byte-for-field, wrong current right+2 rejected, real right_y used rather than pixel.y. Deleting rejection branch must fail.
- [ ] Register test/header API, initially build/run with empty constructor/no-op Filter to observe expected rejection assertion FAIL. Record RED output before algorithm implementation.
- [ ] Implement validated CV_8UC1 same-size images; finite pixel/right/right_y/weight validation; negative stereo sentinel is unassessable. Duplicate old IDs unassessable. Forward LK unique old valid stereo inside margins; compact valid forward endpoints before reverse; cache failed tracks as invalid. Filter validates whole current input before any mutation/stat changes, preserves vector order/all survivor fields.
- [ ] Add/check occlusion/blank target, out-of-bounds old/target, empty observations, mono/new IDs, duplicates, repeated Filter and previously rejected ID reintroduction; malformed-image/nonfinite observation throws transactionally. Known literal subpixel shift drives expected results, not gate-generated ground truth.
- [ ] format→format-check→build extra_temporal_cycle_test→run CTest extra_temporal_cycle; retain RED/GREEN logs. Commit task source/tests only.

### Task 2: Pipeline and CLI integration

**Files:** Modify euroc.h, euroc_cli.cpp, euroc_pipeline.cpp; extend same test executable using runtime_data.h API, link euroc_cli.cpp and keyframe_runtime for CLI/direct tests if necessary. No GUI source edits.

**Interfaces:** Consumes Task1 class; produces StereoConfig::stereo_temporal_cycle=false and --stereo-cycle; run.json temporal_cycle {enabled, five counters}. Right_y comment explicitly front-end checking/telemetry only, not backend residual.

- [ ] Write tests: direct cycle+map_input throws before creating output or reading nonexistent dataset; CLI same combination rejects; --stereo-cycle --baseline clears and proceeds far enough to attempt input. On MH first8 frames (explicit arg), off manifest zeros and enabled nonzero attempts/checks. Initial red must be unknown flag/missing rejection/coverage.
- [ ] Add flag/ordered baseline reset and early validation. Per noninitial frame allocate unique_ptr gate from previous.right/images.right/last observations only when enabled; Filter immediately after normal/recovery/anchor MatchStereo, before respective Track. Accumulate statistics once at successful frame end; first frame none. Original anchor rollback snapshot is already filtered.
- [ ] Native summary reports aggregation and enabled; off counters0. Keep actual right_y and observation weights unchanged. No new local-map behavior in this factor (best mode local_map=false).
- [ ] Actual wiring mutant: temporarily omit normal Filter; same real short-image integration check must fail based on surviving inconsistent candidates/counts versus independent gate, then restore and GREEN. Preserve mutant diff/output. If real first8 lacks rejected correspondences, deterministic synthetic EuRoC image-pair fixture supplies mismatch, without modifying benchmark data.
- [ ] format→format-check→full build→related cycle/geometry/loop tests. Run entire registered CTest suite with cmake -E chdir build ctest --output-on-failure; preserve actual exit. Commit after checks.

### Task 3: Independent review and single-factor experiment

**Files:** OUT/round-08-soft-cycle artifacts and ROOT task_plan/findings/progress/state; no extra algorithm changes unless review Important fix verified RED/GREEN.

**Interfaces:** Consumes frozen source/binary hashes, prior R5 records and unchanged evaluator; produces full control/candidate score/segments/native identity manifests and main accept/discard decision.

- [ ] Fresh independent whole-branch review against approved spec/plan, mathematical directions, validation, recovery/anchor wiring and tests. Main grades findings; one necessary fix pass with RED/GREEN and regression verification.
- [ ] Freeze new binary/source and same params. New binary OFF complete MH01 and KITTI00 control, then candidate only +--stereo-cycle. Max2 large native runs concurrent. Both progress/final actual CSV/TUM/native0 and complete3555/4540 same endpoints, frozen20 data/evaluator pins. Report event counters actual coverage, not pixel cost as RPE evidence.
- [ ] Accept only dual nonworse/new control and R5 plus gain; fixed small-gain repeat if required. Otherwise archive patch/binary/evidence and exact-revert new factor; increment consecutive-fail count (R7 known MH regression, complete KI audit first). No default flag change on numerical noise.
- [ ] On frozen final best, run original baseline and best each once on independent V101 with original GT; no tuning from heldout. Update root code only with evidence-backed accepted source delta, format/build/regression after integration. Complete docs with before/after-global scores, failed experiments, models/skills and target status.

## Self-review

Spec coverage: all sections mapped to Tasks1–3; API names consistent. Five Review Focus cases have owning tests. No new dependencies, GT/calibration/evaluator changes, threshold sweep or simultaneous backend factor. Native execution approved by user; proceed within this approved description without another confirmation request. Baseline exact7adc already passed110; isolated baseline will additionally configure/build related tests, full suite rerun for changed snapshot. Original design permits up to550 lines including tests; necessary integration test fixtures may be recorded as a size ruling without changing production algorithm.
