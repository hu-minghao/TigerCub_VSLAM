# Async Stereo Loop Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: superpowers:subagent-driven-development. Execute approved tasks continuously; do not commit or modify .git.

**Goal:** Separate loop detection/PGO from frontend with safe correction publication, FIFO/drain and honest latency accounting.
**Architecture:** Worker owns detector and graph; frontend owns live map. Value packets cross FIFO; acknowledged versioned pose deltas cross back. Existing synchronous path remains for control.
**Tech Stack:** C++17, std::thread/mutex/condition_variable, OpenCV4.2, Ceres1.14, Eigen3, existing Qt viewer.
**Spec:** docs/superpowers/specs/2026-10-23-async-loop-design.md

## Global Constraints

User confirmations/spec are binding. Physical isolated tree /tmp/vslam_async_loop_261023a from current ROOT; preserve ROOT changes. No GT estimator access. All cpp<=500, format registration mandatory. Absolute build cwd, CTest3.16 no --test-dir. Plan/review Sol; code/debug/tests implementer Luna. No native runs concurrent with builds/tests. Only MH01.

## Review Focus

- Pending solve while frontend appends or locally optimizes: apply delta to latest state, retain tails.
- Queue backlog beyond image cache: FIFO/no-drop, owned image bytes, worker-local reader.
- ACK/close/cancel/exception: no deadlock, no stale session publication, join always.
- Accepted vs prepared event: increment only after successful frontend transaction.
- Application latency: include copying/validation/fusion, not merely swap; both threads/time boundaries reported.

### T1 Types, FIFO worker and deterministic backend

Ownership: new async_loop_types.h, async_loop_worker.{h,cpp}, async_loop_backend.{h,cpp}, optional split backend graph/file as needed; new tests/keyframe_async_loop_worker_test.cpp. No CMake/shared existing files. Worker author publishes exact interfaces to sibling before implementation changes, matching spec.

- [x] Define value task (frame, previous_from_current, has_previous, source_epoch, optional owned images), proposal (sequence/base_epoch, keyframe IDs, before/after poses, geometry, solver stats), ACK (sequence/base_epoch, accepted, frontend fusion snapshot/event), stats.
- [x] Worker API Enqueue(task), TryTakeProposal(), Acknowledge(ack), TakeEvents(), CloseInput(), IsFinished(), WaitForActivity(short), Cancel(), Join(), ThrowIfFailed(), Statistics(). Injectable task processor used by deterministic thread tests; submit proposal blocks worker only until ACK.
- [x] Backend class processes FIFO packets using own detector/graph and worker-local reader, solves with existing optimizer. ACK commits graph/cooldown only on acceptance. Events queued to frontend. Persist worker metrics and original match evidence without unsafe UI callbacks.
- [x] Write/run new worker tests for nonblocking slow processor (barriers not fragile sleep), all FIFO tasks, owned/cache-limited images, result/ACK, rejected ACK rollback, failure propagation and close/drain/cancel. Full dataset test not authorized until all build/test ready.

### T2 Frontend correction transaction

Ownership: new async_loop_correction.{h,cpp}, new tests/keyframe_async_loop_correction_test.cpp; only minimal export of existing validation/fusion-match helper in stereo_loop_transaction.{h,cpp}. No CMake. Depends on T1 shared types.

- [x] API bool ApplyAsyncLoopCorrection(proposal, uint64_t& epoch, frames&, points&, keyframes const&, StereoMapFusion&, Relocalizer&, LoopEvent&, ApplyTiming*) (invalid proposal leaves all state unchanged).
- [x] Preserve current local-BA offsets by L'=L*B^-1*C, propagate last correction to newer keyframes, reuse ordinary frame/host-point correction rules and current-state fusion; prebuild relocalizer poses then no-throw swaps.
- [x] Tests synthetic nonuniform correction, post-snapshot new KF/ordinary/point, live localBA modification, map projection invariance, current cache poses, invalid/duplicate/stale epoch strong rollback. Export/reuse existing geometry validation and match building; no threshold changes.

### T3 Integration, CLI, metrics and lifecycle

Ownership assigned after T1/T2 interface review: new async_loop_session.{h,cpp} as frontend-owned glue; euroc.h/cli/pipeline; minimal runtime metrics data only if necessary; CMakeLists/cmake/Extras/tests CMake; new integration test and user docs.

- [x] Add opt-in flag and ordered --baseline reset; validate async dependencies before I/O. Sync path untouched when off.
- [x] At counted frame start pump results/events; after frontend localBA+relocalizer enqueue keyframe with relative edge from latest live previous KF. Keep frontend canonicalization/synchronization via own fusion. Session owns backend before worker, explicit cancel/join destructor.
- [x] At EOF close queue and pump ACKs until all tasks processed before output/final BA; checkpoint for cancel/pause, worker never calls UI builder.
- [x] CSV/summary/run metadata and drain timing. Synthetic pipeline test plus cancel/restart tests. All new source/header/test format/build registration.
- [x] format/check/build、9项最终定向测试、完整123/123项CTest通过；日志与返回码归档。

### T4 Review, benchmarks and ROOT transfer

- [x] Independent code review/spec and main mathematical audit. C++和benchmark门禁窄复审均通过；修复项已落候选副本。
- [x] Build/cache/source/input/argv identity records. Three 400-frame configs: pure baseline, sync enhanced, async enhanced; all raw outputs retained. Do not tune thresholds.
- [x] Complete full sync/async MH01 and fixed evaluator (1m metrics), compare before/final; report frontend timing, backlog/drain, loop count/corrections, CPU/RSS; no unsupported realtime claims.
- [x] Main reviews evidence; transfer only approved paths if valid functionality with honest experimental accuracy status. ROOT preimage SHA must match captured originals; if changed reconcile instead of overwrite. ROOT format/check/build/tests required before completion.
- [x] Update task_plan/findings/progress and final report including limitations and next efficiency work. No automatic push/commit/deploy.

## 2026-10-24 阶段结果

T1–T4全部实施及验证完成；ROOT格式/全构建/9项相关测试通过，候选完整123项通过。完整实验有效但精度strict guard失败、实时未达；按T4仅保留默认关闭的实验开关，未替换同步默认。报告见docs/experiments/2026-10-24-async-loop-results.md。下一阶段优先算法效率与增量地图事务，需另立单因素假设；本轮没有启动新优化批次或KITTI。
