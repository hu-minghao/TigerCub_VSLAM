# Deferred Local BA Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Retain and service one latest optional local-BA request across frames without delaying formal keyframe completion.

**Architecture:** An owner-thread `LocalBaScheduler` stores only an intent. Service first applies available feedback, checks real worker load, then builds/submits a window tagged with the current map token. Integration is opt-in and keeps the disabled path unchanged.

**Tech Stack:** Existing C++17/CMake/CTest/Ceres/Qt, no new dependencies.

**Spec:** `docs/superpowers/specs/2026-11-13-deferred-local-ba-design.md`, user confirmed 2026-11-14.

## Global Constraints

- worker 在途容量仍为 1，调度器待处理意图容量为 1。
- 每个已正式提交关键帧最多产生一个可选 BA 请求。
- 正式帧/点提交、触发/接纳、BA 选择算法及 24000 观测预算、迭代数保持原值。
- `--defer-local-ba` 默认关闭；禁用 BA、dense、async-loop、replay 组合启动拒绝。
- Only owner modifies active map; worker solves private windows. Never retain borrowed views across writes.
- Existing 27-column backend_load.csv contract remains unchanged; schedule pending is separate from worker queued and keyframe pending.
- Functional cpp files <=500 lines; register new sources/headers for build and format.
- Ordered format → format-check → full build -j2 → related tests. Root alone runs heavy fullsuite/datasets, serialized with builds.
- Preserve uncommitted B1; no automatic commit/push or cleanup of existing snapshots. Snapshot each task for review.

## Review Focus

1. Ready result must be consumed before busy decision; no deadlock/starvation on result_ready (T1 real gate).
2. Repeated keyframe identity must not create same-revision resubmission or relax feedback guard (T1 duplicate case).
3. Pending logging failure/exception must not submit extra work or throw during destructor cleanup (T1 /dev/full and unwind).
4. Finish must consume existing job before building the last fresh window and must not stop worker too early (T1 gate finish + T2 integration).
5. Flag off, incompatible modes and raw GUI configuration must preserve prior contracts (T2 CLI/production/runtime cases).

## File Structure and Shared Interfaces

New `src/extras/vslam_keyframe_localization/local_ba_scheduler.h/.cpp`: intent lifecycle, owner-thread enforcement, event CSV and counters. Split logging into `local_ba_schedule_log.cpp` only if needed for 500-line limit; no generic task framework.

Public value interfaces (names/types binding across tasks):

```cpp
struct LocalBaScheduleStatistics {
  size_t requested = 0, submitted = 0, superseded = 0, skipped = 0;
  size_t cancelled = 0, deferred = 0;
  double drain_ms = 0;
};
struct LocalBaServiceResult {
  BundleSubmitMetrics feedback, submission;
  bool attempted = false;
};
struct LocalBaFinishResult {
  LocalBaServiceResult service;
  BundleSubmitMetrics finished;
};
class LocalBaScheduler {
 public:
  LocalBaScheduler(const std::filesystem::path& output, bool profiling);
  ~LocalBaScheduler();  // noexcept cleanup of remaining intent, no map writes
  void Request(const LocalMappingBackend& backend);
  LocalBaServiceResult Service(LocalMappingBackend& backend,
                               BundleWorker& worker, int frame);
  LocalBaFinishResult Finish(LocalMappingBackend& backend,
                             BundleWorker& worker);
  void CancelPending(const std::string& reason);
  bool pending() const;
  LocalBaScheduleStatistics Statistics() const;
  void Flush();  // new log I/O included before frontend total capture
};
```

Noncopyable, bound to creator thread. Request must refer to latest formally committed keyframe, retain its full source token plus steady clock and serial; duplicate identity rejected without counters/events, monotonic identities within session. Source token is provenance, not delayed submit tag. Service allowed on ordinary current frame; `frame` must equal current reference frame. Invalid/missing/foreign pending context cancels, no window built. Geometry/revision advancement alone rebuilds current window, no stale token reuse. Load.stopping cancels; busy defers once per request. Successful submit removes pending; unusable terminal skipped; all request terminal events unique.

CSV ordered header:
`request,trigger_frame,trigger_timestamp,service_frame,event,reason,wait_ms,request_revision,request_geometry_generation,submit_revision,submit_geometry_generation`
Events requested/deferred/submitted/superseded/skipped_unusable/cancelled. Reasons are fixed comma-free messages (no arbitrary exception text). Submission columns empty except submitted. Lazy file only profiling+first event; classic locale, finite measured values; checked flush. Unwind cancellation still increments stats and attempts event output without allowing log errors to replace original exception. No unbounded retained event history. At quiescence requested = submitted+superseded+skipped+cancelled.

### Task 1: Owner-thread single-slot scheduler and real-worker tests

**Files:** Create scheduler header/cpp and `tests/keyframe_local_ba_scheduler_test.cpp`; modify `cmake/Extras.cmake`, root `CMakeLists.txt`, `tests/CMakeLists.txt` as required by actual source organization. Reuse `tests/keyframe_backend_load_fixture.h` without altering existing assertions.

**Interfaces:** Consumes existing backend Read/CurrentToken/ApplyBundleFeedback, worker Load/SubmitTagged/WaitUntilIdle/FinishTagged. Produces shared interfaces above.

- [x] Write failing tests for Request/Service/Finish with real GatedCamera and real owner. Assert busy request remains, coalescing capacity 1, ordinary frame service, current-source tag after geometry/revision advance, no full map counts change, duplicate identity rejected, missing/foreign context cancellation, unusable skip, thread violation, stopped-worker cancellation, finite finish, destructor cancellation and checked log failure. Avoid fixed sleeps and release gate before worker destructor on all failures.
- [x] Register tests `extra_local_ba_scheduler` and needed source/header formatting. Run format/check before compile; capture API compile RED showing missing scheduler, not unrelated fixture failure.
- [x] Implement minimal scheduler; service applies ready feedback first even if no pending, loads worker only after apply. At most one Submit per Service. Finish closes Request, waits existing worker idle without stopping, invokes Service on current frame (if map empty just cancel/no submit), then owner ApplyBundleFeedback(worker,true). No normal-frame WaitUntilIdle. Mark drain elapsed in Statistics. An exception cancels remaining intent then propagates; destructor never writes map or throws.
- [x] Run ordered format/check/fullbuild and scoped tests: scheduler, bundle_load, backend_load, versioned_bundle, feedback_validation, local_mapping, mapping_updates/background. Check no new warnings. Self-review and report exact RED/GREEN commands/evidence, changed files, concerns.
- [x] Freeze task snapshot and independently review spec+quality; no commit without user request.

### Task 2: Opt-in production, CLI, diagnostics, summaries and GUI integration

**Files:** Modify `euroc.h`, `euroc_cli.cpp`, `stereo_pipeline_config.cpp`; `euroc_pipeline.cpp`, `euroc_pipeline_updates.h/.cpp`, `euroc_pipeline_finish.h/.cpp`; `stereo_run_summary.h/.cpp`; README. Add `tests/keyframe_local_ba_schedule_pipeline_test.cpp`, extend `tests/keyframe_pipeline_config_test.cpp` and `tests/keyframe_raw_runtime_test.cpp` for opt-in coverage. Update corresponding CMake lists. All src names rooted at `src/extras/vslam_keyframe_localization/`.

**Interfaces:** Consumes T1 scheduler API. Adds `StereoConfig::defer_local_ba = false`. Appends `LocalBaScheduler* local_ba_scheduler = nullptr` to updates and finish aggregate structs so existing initialization sites remain valid. Appends `LocalBaScheduleStatistics local_ba_schedule_statistics` to run summary context, retains all preexisting fields.

- [x] Write RED CLI/validation test for flag default false, parsed true, raw allowed, no-ba/dense/async-loop/map_input rejected before output creation. Write real synthetic pipeline test proving schedule file/counters at opt-in, all admitted keyframe processed, old modes off/no new file, profiling off still stats. Ordinary-frame retry/coalescing semantics proven deterministically in T1, not inferred from timing-dependent synthetic runs. Add raw runtime opt-in synthetic case with BA on and no unsupported final prompt; preserve existing BA-off GUI/headless equality assertions. Extend real raw test optional trailing `--defer-local-ba` argument for same controls/exports on datasets; old argc modes unchanged.
- [x] Capture meaningful RED (new API missing or expected output absent), format/check before each build. Implement flag parsing/help/validation and append contexts. Construct scheduler only when flag true, after backend and before its consumers, so cleanup outlives event use while worker still exists.
- [x] In enabled updates, replace old keyframe-only BA block with Request on keyframe and Service on every frame after all existing mandatory updates/aliases. Keep disabled block at old location unchanged. Service handles ready feedback, so log returned feedback only when nonempty; record attempted submission only when attempted, avoiding fabricated skipped events in `LocalBaRunStatistics`. Preserve boundary ApplyBundleFeedback flow. Wrap service in existing LocalBa timing; no new solver/math changes.
- [x] At existing pre-total FlushBackendLoad site, flush schedule too. In finish enabled branch call scheduler.Finish instead of old worker finish, record service feedback/submission/finished metrics once, pass Statistics to summary before final export. Disabled path retains old flow. Unexpected exception cancels pending via RAII/destructor and keeps worker's current join behavior. No finish work during frame loop.
- [x] Add `local_ba_schedule` run.json object with enabled, requested/submitted/superseded/skipped/cancelled/deferred/pending and drain_ms. pending is 0 on successful completion. Validate finite drain_ms. Include no fake worker measurements; preserve B1 CSV schema. README documents flag, compatibility, request vs actual BA result and explicit queue/drain semantics.
- [x] Run ordered format/check/fullbuild and related tests including all T1 tests, pipeline_config, backend_load_pipeline, mapping_updates, raw_runtime, runtime integration and CLI diagnostics. Self-review/report, snapshot and independent task review.

### Task 3: Whole-stage review and serialized representative acceptance

**Files:** `experiments/local-backend-b2-261113/{task_plan,findings,progress,acceptance}.md`, review/source manifests and small root acceptance helpers only. No algorithm trials mixed into acceptance.

**Interfaces:** All T1/T2 production paths; exact CSV/counters and unchanged B1 budget contracts.

- [x] Freeze all source and binary identities; dispatch independent whole-B2 review against pre-T1 snapshot. Fix confirmed findings in one scoped wave and re-review affected surface. Root retains review/RED/GREEN evidence.
- [x] Run full CTest once using `cmake -E chdir build ctest --output-on-failure` (installed CTest does not support `--test-dir` reliably), serialized without data/build contention. Never interpret zero tests as success.
- [x] Run matched full MH_01 B1-vs-enabled and full raw GUI1927 B1-vs-enabled using retained B1 binaries and explicit flags through updated raw test. Exact config matches previous B1 profiling/online/stages/globalBA conventions. Sequentially record commands, output paths, exit codes and source/binary hashes. No overwrites. Existing B1 data can inform comparison but use nearby baseline when temporal variation affects interpretation.
- [x] Validate schedule exact header, event identities/order/unique terminal/counter conservation, source vs submit versions and final pending=0; B1 load 27-column/mode/version checks still pass. Real data must complete required frames and GUI controls/pixels/export; no raw ATE claim without GT. Use deterministic T1 tests for state semantics, not random counts as proof of coalescing.
- [x] Evaluate MH online/final ATE and existing translation/rotation RPE gates, frontend/publication P95/P99, raw early/middle/late tails and drain_ms/task counts. Do not claim performance recovery based on correctness or average alone. Source/binary matches final checks. Record failures/limits and recommendations; default stays off regardless of unproven speed gains. No automatic commit/push.

## Self-review and execution

Spec coverage: task capacity/lifecycle/logging T1; production/flag/summary/GUI T2; full quality/performance T3. Shared names/types copied once above. Test edge cases map to Review Focus items 1–3 T1, 4 T1+T2, 5 T2. Source structure follows current project; logging split only if size demands it. Plan operational details concretize confirmed design and do not expand scope. Existing AGENTS.md specifies implementer/reviewer delegation; use SDD continuously under user's implementation confirmation, no repeated plan approval. Preserve all B1 files/snapshots; task snapshots replace unrequested commits.
