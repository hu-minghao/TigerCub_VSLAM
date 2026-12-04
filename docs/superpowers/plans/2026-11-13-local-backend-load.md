# Local Backend Load Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development to implement this plan task-by-task. Steps use checkbox syntax for tracking.

**Goal:** Expose real background BA load through owner resources and bounded production diagnostics without changing estimation/admission/scheduling semantics.

**Architecture:** A small value snapshot describes queued, running and completed-unapplied work. Owner-thread refresh stores it with explicit frame/time/mode; telemetry logs the cached sample at three documented production points. SubmitTagged remains the atomic submission authority.

**Tech Stack:** C++17, existing std::thread/mutex/steady_clock, CMake/CTest and CSV diagnostics.

**Spec:** docs/superpowers/specs/2026-11-13-local-backend-load-design.md (user confirmed B1 on 2026-11-13).

## Global Constraints

- Baseline4bbfa0d in existing linked worktree huminghao/vslam; preserve unrelated work. No auto commits/push/merge/reset. Root records review snapshots instead.
- B1 only: no new scheduler, changed keyframe triggers/admission, BA budget/selection/solver math or background live-map writes.
- C++17, functional cpp<=500lines; register new sources/tests/headers in PROJECT_SOURCES/PROJECT_FORMAT_FILES and targets.
- Required order format→format-check→fullbuild-j2→scoped tests. Root alone runs fullCTest and datasets, serialized against heavy builds.
- Real RED before product changes, deterministic thread synchronization (not fixed sleeps); fresh implementer and task reviewer, then final whole-B1 review.
- Load query may wait for existing mutex, never waits for solve completion, applies/consumes results or changes map versions. No lock-free promise.
- Tests/reviews and source/binary/config/accuracy/performance evidence retained; report any unmet target, no relaxed gates.

## Review Focus

- Queued and running are different despite old solving_ combining both; sum counts per job<=1.
- Completed but unapplied jobs block new submissions and remain visible until consumption/rejection, including errors and tagged jobs legacy Apply cannot drain.
- Stop/error paths publish consistent counters and latest completion without stranding a running flag or deadlock.
- Owner resource samples have frame/time/freshness; background sampling is advisory, not a reservation. Off-thread mutation remains rejected.
- Disabled/synchronous modes have no fabricated worker counts/timing; profiling off produces no backend_load.csv, row I/O is included in frontend totals when enabled.

### Task 1: Actual worker load value and lifecycle

**Files:** create src/extras/vslam_keyframe_localization/backend_load.h and tests/keyframe_bundle_load_test.cpp; modify bundle_worker.h/.cpp, root CMakeLists.txt and tests/CMakeLists.txt.

**Interfaces produced:**
- `BundleLoadCompletion { double solve_ms; LocalBaStatistics selection; bool usable; }`, solve_ms measures worker solve wall duration, including failed execution, distinct from solver's existing internal timing. Selection iterations remains the configured limit, not actual executed iterations.
- `BundleLoadSnapshot { steady_clock::time_point sampled_at; size_t queued,running,result_ready; bool stopping,submission_available; optional<double> oldest_job_age_ms; optional<BundleLoadCompletion> last_completed; }` in backend_load.h. Absent means unmeasured/not applicable, never fabricated zero.
- `BundleWorker::Load() -> BundleLoadSnapshot` returns a value under existing mutex. Single-job capacity and existing submission rejection predicates unchanged.
- `BundleSubmitMetrics::load_at_submit` optional snapshot captured immediately after successful enqueue while still holding mutex, for exact queued-state evidence. Both Submit and SubmitTagged set it; rejected/skipped submissions leave it absent. Public Load and this capture share a private locked helper.
- Same header defines `BackendOptimizationMode {kDisabled,kBackground,kSynchronous}` and `BackendLoadFeedback {mode; int frame=-1; steady_clock::time_point refreshed_at; optional<BundleLoadSnapshot> worker;}` for Task2, with mode default disabled. No map handles or pointers in values.

- [x] Read worker/selection/factory/camera tests and CMake dependencies.
- [x] RED new real-worker tests: successful submit reports queued1/running0, blocked real solve reports queued0/running1, repeated Load does not consume/wait, completed-unapplied reports ready1 and refuses new submission, drain restores idle. Real projection-dependency barrier may block solver outside worker mutex; no solver algorithm stubs or fixed sleep. Existing model injection seams may be used; no public test-only scheduler controls.
- [x] Add tests for no-job optional absence, finite nonnegative/monotonic age during one job, latest successful and failed completion/actual selection, legacy tagged bypass guard, stop/finish behavior. Error injection through actual dependency; ensure gates release on failure.
- [x] Implement job enqueue/start timestamps and most recent completion under existing mutex; derive running from actual dequeued execution state, retain solving_ semantics if convenient. Observation must not alter result math or ownership.
- [x] Run meaningful RED then GREEN. Configure if needed, orderedformat/check/fullbuild-j2; run new extra_bundle_load plus versioned_bundle, feedback_validation, tracking_budget, local_mapping, model_optimizer, raw_pipeline and related existing worker tests. No dataset/fullCTest. Write experiments/local-backend-261113/task1-report.md with exact evidence, checks/exits, files/limitations; no auto commit.
- [x] Root snapshots accepted delta and obtains independent spec+quality review before Task2.

### Task 2: Owner resource wiring and bounded profiling log

**Files:** modify local_mapping_types.h, local_mapping_backend.h/.cpp, euroc_pipeline.cpp, euroc_pipeline_updates.h/.cpp, frontend_telemetry.h/.cpp, README.md and CMake/test registration; create tests/keyframe_backend_load_test.cpp. Keep each cpp<=500; split responsibility only if needed.

**Consumes:** Task1 exact types and `BundleWorker::Load()`.

**Interfaces produced:**
- Append `optional<BackendLoadFeedback> optimization` to BackendResources, preserving first3 aggregate fields/callers; `LocalMappingBackend::UpdateOptimizationLoad(BackendLoadFeedback)` stores a value after CheckAvailable on owner thread. Resources returns cached sample, preserves mapping_available/pending, and derives optimization_busy only for present background worker as !submission_available. This does not change Admit or KeyframePolicy behavior. Reject mode/worker mismatch and negative refresh frame; no map revision advance.
- `RefreshBackendLoad(const EurocPipelineUpdates&, int frame, const char* sample)` obtains actual worker Load when present; otherwise mode synchronous if bundle_adjustment enabled, disabled otherwise. Stamp frame/refreshed_at, update owner, then call telemetry. It must not submit/drain/apply/wait.
- `FrontendTelemetry::RecordBackendLoad(int frame,const char* sample,const LocalMapToken&,const BackendResources&)`; profiling-only backend_load.csv opened lazily, finite scalar rows. Include frame/sample/mode/map_revision/geometry_generation, integer source and refresh monotonic ns, sample_age_ms, mapping_available/mapping_pending/optimization_busy, worker queued/running/result_ready/stopping/submission_available, oldest_job_age_ms and last-completion solve_ms/usable/selected-workload/iteration_limit. Nonbackground/unmeasured worker values are empty, mode explicit. Sample age derives from worker sample or feedback refresh. Buffered writes flushed/error checked by new `FrontendTelemetry::FlushBackendLoad()` immediately before the production frontend_total_ms clock capture; existing stage-log flush timing stays unchanged. Bound3rows/frame.
- Production calls RefreshBackendLoad at `after_boundary` (after ApplyMappingBoundaryUpdates), `before_admission` (after tracking publication before CommitTrackedFrame), and `after_update` (after ApplyCommittedFrameUpdates, before hooks/output). Initial frame included; replay-only path does not fabricate live samples.

- [x] RED owner test: actual queued/running/result-ready worker sampled through production RefreshBackendLoad, Resources busy state truthful, cached frame/time retained and queries leave map token unchanged; admission remains possible despite busy BA when mapping slot is free. Verify off-thread update rejected and mode mismatch error.
- [x] RED synthetic ProcessEuroc integration: profiling on yields exactly3rows/frame with sample ordering and correct explicit mode, profiling off no backend_load.csv; at least background/disabled/synchronous configurations. Verify timestamps/validity unchanged, joins with tracking_budget.csv by documented phase. Do not assert nondeterministic running appears in tiny real sequence; deterministic worker integration covers this.
- [x] Implement exact interfaces and wire actual worker, not fake always-busy state; validate logs contain no nonfinite timings and empty unavailable values.
- [x] README document state meanings, source sample freshness, modes, diagnostic switch and remaining synchronous mapping; no claim B2 scheduling is implemented.
- [x] Orderedformat/check/fullbuild-j2 and new tests plus affected owner/worker/tracking/config/telemetry/raw/model/snapshot/update/finish tests. Write task2-report.md, no datasets/fullCTest/commit.
- [x] Root creates review package, obtains fresh independent task review and fixes findings before final acceptance.

### Task 3: Whole-B1 review and root acceptance

- [x] Freeze source and binary identity; broad B1 review against4bbfa0d, spec, plan, ledger rulings. Do not re-review unrelated pre-existing F2/F3 internals except interactions.
- [x] Root full suite: `cmake -E chdir build ctest --output-on-failure` (old CTest ignores --test-dir). Serialize heavy data/builds.
- [x] Fresh fullMH3682 with profile/online/stages and existing finalBA, defaults1200/gap5/window10/8local/30global/threads4,2,4; compare same-stage online/finalATE and existing RPE gates to baseline4bbfa0d evidence. RawGUI1927 same raw test config, profileload CSV3rows/frame, compare P95/P99 and early/mid/late plus actual BA counts. Prefix rawlocal/KITTI only if new configuration wiring concerns justify them or synthetic coverage fails.
- [x] Validate backend CSV schema/rowcount/phase/modes/version join/nonnegative age/no invented missing measurements, and evidence of real load on representative runs. Profiling overhead and asynchronous timing variation disclosed. No accuracy threshold relaxation, no byte-identity claims.
- [x] Update experiments/local-backend-261113 task_plan/findings/progress/acceptance and spec status. Final report scope, checks, metrics, every ledger Ruling with cost, remaining B2/B3. Leave implementation reviewable; no auto push/merge/commit.

## Plan self-review

All B1 spec sections map to Tasks1–3. Task1 types consumed identically by Task2; Task2 alone changes production sampling/logging; Task3 alone owns heavy tests/data. Five review-focus cases have explicit Task1/Task2 tests. Three fixed phases bound log volume; disabled profiling remains observable through resources but produces no file. B2/B3 remain separately scoped. No unanswered design question requires another user approval; 2026-11-13 confirmation authorized execution of this exact B1 scope.

## Final execution status
B1 functional/quality-gate acceptance complete; see experiments/local-backend-261113/acceptance.md. All184CTestPASS; same-configMH/fullrawandonejustifiedtemporalrawcontrolcomplete; exactloadschema/version/statecoveragePASS; helperP2fixedwith51scenariosandscopedreview. Performance equivalence/zero-cost NOT claimed: MHfrontendP99134.67→173.26ms; raw113.36msnearbyoldcontrol→116.46msB1. No tuning/admission/schedulerchanges, no newcommit/push. ThreeledgerRulingsandcostsrecordedintheacceptance.
