# Reader Stall Fix Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans. Execute without another user check-in: user explicitly requested fix and said continue.

**Goal:** Isolate measured intermittent synchronous reader stalls with bounded ordered input preparation and truthful physical/read-wait telemetry.
**Architecture:** One owned input producer calls unchanged EurocReader::Read; a bounded queue delivers exact StereoImages in order. ProcessEuroc owns/join lifecycle and logs both actual source work and foreground acquisition.
**Tech Stack:** C++17, existing Threads/OpenCV/CMake.
**Spec:** docs/superpowers/specs/2026-11-17-reader-stall-design.md.

## Global Constraints

No image/calibration/noise/estimation/KF/BA policy changes. Raw remains raw. Capacity max16 and32MiB (single oversized frame permits1), input-only memory. No CLI branches. Frame cpp≤500lines. Format→format-check→build→related tests. Full same-input MH/raw regressions. Existing isolated branch huminghao/vslam, no pushes.

## Review Focus

- Partial startup/empty replay: no out-of-range reads or stranded thread.
- Future bad image: preserve good earlier IDs, throw only on requested bad ID.
- Cancellation while waiting/full queue: hook on consumer thread outside locks, no thread leak.
- Mat/exposure ownership: no buffer reuse, exact pixels and exposure in both camera modes.
- Timing: source_read_ms remains visible; initial acquisition and queue/flush/shutdown cannot be hidden from reported totals.

### Task 1: bounded ordered loader and deterministic slow-input regression

Files: new stereo_image_prefetch.h/.cpp; tests/keyframe_image_prefetch_test.cpp and fixture as necessary; CMakeLists,cmake/Extras,tests/CMakeLists.

Interfaces (builder may settle exact names consistently): Loader(int)->StereoImages; Next(expected_id, cancel_checkpoint)->{frame,images,source_read_ms,acquire_wait_ms,queue_depth}; Stop(); Statistics(); capacity helper from validated dimensions. Owned std::thread, mutex/CVs; noncopyable.

- [x] Write RED tests for spec lifecycle, future loader blocked while earlier images consumable, capacity, errors, ownership and order.
- [x] Implement minimal producer/consumer; no mutable image reuse, no hooks in worker, no polling producer or worker global cv settings.
- [x] Verify source delays are recorded and frontend prepared-read doesn't await blocked future item; event-based assertions and bounded outer deadlock timeouts.
- [x] Format/check/build/focused tests, report exact failures/results.

### Task 2: integrate and preserve timing/accounting

Files: euroc_pipeline.cpp; input logging module if needed; real reader/pipeline tests; CMake lists.

- [x] New production test checks input artifact consumed/read counts, ordering/profile toggles/replay and exact image identity.
- [x] Create stream after archive replay, start at actual next formal ID; online loop acquires record via existing kRead measurement. Stop before FinishEurocPipeline; destructor safe on exceptions.
- [x] Add profile-only image_input.csv and always summary JSON. Log/flush on main inside frame total. Include final source/wait/capacity/stop stats with schema and clear units.
- [x] Real pinhole/raw pixel/exposure equivalence and GUI pause/step/restart tests, negative load/cancel behavior.
- [x] Format/check/build/focused verification; remove temporary production debug code (diagnostic copies retained only in results).

### Task 3: final review and metrics

- [x] Independent read-only code review, fix load-bearing findings.
- [x] Full build and nondata suite, original stall feedback/captured waveform check; MH/raw full sequences with current input timing+source timing; default registered dataset tests.
- [x] Compare original end-to-end stage mean/P95/max, actual source work, acquisition waits, frame/trajectory validity and ATE; retained failure record. Do not claim physical disk fixed or all possible external stalls eliminated.
- [x] Update experiment task_plan/findings/progress and acceptance with skill, successes/failures/limits and next step; local checkpoint if appropriate, no push.

Self-review: Tasks1/2 share producer records/stats/CMake and are implemented sequentially by one scoped implementer to avoid interface races; root owns independent runtime probes and final datasets. User has authorized this bug fix, so routine interface choices are root rulings, not another approval gate.
