# Frontend Measurement and Exact BA Index Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development to implement task-by-task. Checkboxes track progress. Do not commit or mutate .git.

**Goal:** Measure actual frontend bottlenecks and preserve online precision while removing local BA's irrelevant historical observation scans.
**Architecture:** Add opt-in frontend telemetry/continuous-odometry output without changing estimation. Then index the exact existing BA factors while retaining full historical fixed constraints. This is stage A of the approved versioned-map design; stage B gets its own dependent plan after these interfaces/evidence exist, without another permission pause.
**Tech Stack:** C++17, existing Ceres1.14/OpenCV4.2/Eigen, std::chrono/fstream; no new solver library.
**Spec:** docs/superpowers/specs/2026-10-24-versioned-local-global-map-design.md

## Global Constraints

- User explicitly confirmed full design and Sol planning/review, Luna implementation; proceed continuously. Do not re-ask plan approval for routine implementation choices.
- Current ROOT copied with independent inodes to /tmp/vslam_separation_261024a; original source preimage manifest experiments/frontend-backend-separation-261024/root-before.json. Product edits only in candidate until review/validation. .git read-only, preserve all user changes, no push/commit.
- C++17, Google/.clang-format; each new/modified feature cpp<=500 lines. Current pipeline490 lines: extract existing final JSON summary to helper before adding instrumentation; no unrelated formatting changes.
- Register all new source/header/tests in root PROJECT_SOURCES/PROJECT_FORMAT_FILES and cmake/Extras.cmake/tests CMake. format→format-check→build→tests, absolute candidate build cwd. Use cmake -E chdir BUILD ctest; CMake3.16 --test-dir is invalid here.
- No builds/tests concurrent with native timing runs. Only MH01; GT evaluation only; original frozen metric support 3682/3638+44/3555 and scripts unchanged. Runtime total cap removed, frontend mean/p95 goal50ms unchanged.
- New diagnostics default off except stage CSV follows existing --profile-frontend; new --record-online-odometry and --indexed-local-ba default false, --baseline resets them in ordered parsing. Unsupported combinations rejected before I/O.
- Each experimental factor independently frozen/verified/kept or reverted. Max10 metric iterations, stop3 consecutive failures; do not repeat prior reverse-BF, reciprocal-LK or Jet6 failures.
- Report task status/logs under ROOT experiments/frontend-backend-separation-261024, not candidate-relative paths. Durable experiment raw outputs unique; large builds/scratch under /tmp. No metric/data changes.

## Review Focus

- Normal local BA/failed relocalization must not update the odometry bridge or hide real estimation errors; only accepted global correction changes it.
- Frame starts with one global rebase before tracking, including multiple commits/reference pose direction; never include EOF/future correction in first-output log.
- Historical fixed boundary includes i<=begin, all selected point observations and original order, duplicates and weights; no crop to10KF-only graph.
- Index invalidation on observation removal, merge/canonicalization, near-KF insertion and rejected loop; stale observation ordinals never enter Ceres.
- Diagnostic output errors propagate, unsupported replay rejected, old run metadata/trajectory formatting unchanged, off mode has no extra clock/solver behavior.

### Task 1: Opt-in stage telemetry and continuous online output

**Ownership:** implementer owns candidate-only modifications below, including registration/tests; no native benchmarks until main review release.
**Files:**
- Create src/extras/vslam_keyframe_localization/frontend_telemetry.{h,cpp}
- Create src/extras/vslam_keyframe_localization/online_odometry.{h,cpp}
- Create src/extras/vslam_keyframe_localization/stereo_run_summary.{h,cpp} to extract current final manifest block verbatim (structure only)
- Modify euroc.h/euroc_cli.cpp/euroc_pipeline.cpp/stereo_optimizer.cpp, trajectory_output.{h,cpp}, root CMake/cmake Extras/tests CMake
- Create tests/keyframe_frontend_telemetry_test.cpp, tests/keyframe_online_odometry_test.cpp; extend actual existing CLI/runtime integration test coverage as needed.

**Interfaces:**
- OnlineOdometryBridge: CameraPose Pose(const CameraPose& global_pose) const; void Rebase(const CameraPose& reference_before,const CameraPose& reference_after). Internal H initially identity; Pose(L)=Compose(L,H); Rebase updates H=Compose(Inverse(after),Compose(before,H)). No GT/frame history access.
- OnlineOdometryLog(output,rectification): void Append(const StereoFrame& first_output,const CameraPose& odometry_pose,uint64_t frontend_seq,uint64_t global_epoch); void Finish(). Writes online_odometry.csv/.tum with exact existing trajectory row convention and online_odometry_state.csv with frame,timestamp_ns,frontend_seq,global_epoch. Each frame once, increasing IDs/timestamps, exceptions on bad stream. No EOF rewrite.
- Export a shared trajectory row writer in trajectory_output.h with ostream references, frame and rectification, so old/full and new/stream formatting share exact code; keep old public WriteTrajectoryFiles API.
- FrontendStage enum / FrontendTelemetry utility accumulates named stage times and can measure callable scopes (return value or void preserved); clock is sampled only if profiling enabled. Per-frame CSV frontend_stages.csv. Record read/map_update/optical_flow/stereo/temporal_cycle/pose/relocalization/anchor/local_map/keyframe_mapping/loop_sync/patch_cache/triangulation/local_ba/alias_sync/relocalizer_index/enqueue/hooks_output/unattributed plus old total. Nested times are reported separately, not summed twice.
- BundleTiming{build_ms,solve_ms,postprocess_ms}; append optional timing pointer to Bundle after existing checkpoint argument. No solver parameters/factor graph changes. Build/solve/postprocessing timing sampled only when requested. Frontend telemetry reports BA breakdown alongside local_ba total.
- Extract WriteStereoRunSummary(output, StereoRunSummaryContext const&) into stereo_run_summary, context carries existing config/camera/counts/seconds/cycle/local-map/joint flags and existing nullable loop/session pointers; preserve all JSON fields/values and add only new diagnostic flags. Builder may choose exact context layout; no algorithm extraction.

**Steps:**
- [ ] Read cited source, headers, tests, CMake and AGENTS; configure candidate Release/extras/ROS/FBoW with same dependency dirs as old validated control, build current keyframe targets and run relevant baseline tests before edits. Save commands/rc/logs; do not claim old logs are fresh.
- [ ] Add meaningful RED tests for generic noncommuting SE3 bridge, repeated rebase continuity, normal Pose does not update H, log immutability/format/sequence/error and stage aggregate consistency. Run failing tests with actual failures recorded (new target absent is not the only evidence).
- [ ] Implement helper classes and summary extraction; add --record-online-odometry baseline-reset/manifest. Reject online recording with --refine-map before reader/output. Keep all estimator flags/thresholds/RNG/solver paths unchanged.
- [ ] Integrate stage measurements around existing calls without changing call order; capture frames.back().pose before and after any accepted synchronous/global/asynchronous correction, update bridge exactly for accepted global/legacy graph correction prior to that frame's first output. For async BeginFrame Pump use applied status; for sync path compare accepted-loop/graph counters and reference last published frame pose, not new current KF. All updates occur before logging current frame; if a legacy case cannot satisfy correct reference, reject that diagnostic combination explicitly rather than silently log wrong odometry.
- [ ] Emit one online row after current frame's normal localBA/alias maintenance, before frame hook; record frontend_seq monotonically once/frame at this stage. Global epoch comes from async session or equivalent accepted-global correction counter. EOF drain/final BA never rewrites rows. Measure new mandatory output work inside old frontend total; profiler own row I/O remains separately disclosed as old profiler excluded it.
- [ ] format/check/build then new bridge/telemetry and relevant runtime/global/async/trajectory tests; verify <=500 feature cpp. Unit/synthetic integration inject accepted correction through frame boundary, no GT; default diagnostics-off path remains untouched in math.
- [ ] Write task report with exact changed paths, tests/rc/logs, failures, interface notes, source hashes; main reviews spec+quality before native. No git commits, no additional agents.

### Task 2: Fixed controls and profile/online baseline

**Files:** new experiments/frontend-backend-separation-261024/protocol.preregistered.json, benchmark_driver.py, summary script/manifest/status/results; no C++ changes in this task.
**Interfaces:** consumes Task1 flags and frontend_stages/online_odometry outputs; reuses original runner.evaluate_run for original two stages and original distance evaluator for online with same3555 endpoints. Original scripts/data/protocols not modified; new metadata is own schema, not forged old runner metadata.

- [ ] Prepare fixed case matrix before native: Task1 diagnostic enhanced sync400 and enhanced async400; after Task3 code/tests exist, same final factor binary runs indexed-off sync400, indexed-on sync400, enhanced sync full baseline and indexed-sync full candidate. Same --baseline --euroc-dir MH01/mav0 --no-gui --profile-frontend --record-online-odometry --global-loop-closure --loop-vocabulary exact existing orb_vocab.fbow --global-iterations100 --stereo-cycle --anchor-tracking; async adds only --async-loop-closure. No repeats/selection. Full async baseline deferred unless its missing online/control evidence is actually needed by stage B; old full async source identity/timing is explicitly historical reference.
- [ ] Main reviews code/format/build/relevant tests, then freeze source/binary/CMake/input identities and validate fresh native metadata. Initially release only short cases. No native with build/test parallel.
- [ ] Require native0, complete ordered prefix and stage/online timestamps, no dropped/failed tasks. Short speed diagnostic only, full score not fabricated from partial400.
- [ ] Defer the one full sync control until Task3 contains both paths in the same sealed binary; do not spend a full Task1 control run only to repeat after compilation changes. Main then releases full sync baseline and indexed full candidate after applicable short checks; evaluate original progress/trajectory support and online_odometry independently. Legitimate target-miss exit1 is valid; missing data/endpoints/tool errors invalidate sample and block next case. Keep raw/gnu-time/CPU/RSS/all rc and score JSON.
- [ ] Produce stage cost table and selected-point/factor counts from actual data, mean/p95/max/slow-frame counts, bridge correction counts, online RPE and original six metrics. Never choose next factor merely from historic assumption.

### Task 3: Exact indexed local BA factor assembly

**Ownership:** next implementer candidate-only files after Task1 review/baseline identity frozen. New factor starts from Task1 accepted source checkpoint.
**Files:** create stereo_observation_index.{h,cpp}; modify stereo_optimizer.cpp/euroc.h/euroc_cli.cpp/euroc_pipeline.cpp and registrations; new tests/keyframe_observation_index_test.cpp, tests/keyframe_indexed_ba_test.cpp. Any extra source split to enforce500 lines stays within these responsibilities.

**Interfaces:**
- IndexedObservation{int frame_id; size_t observation_index;}; stable observation identity is current frame index plus current observation ordinal, with frame replacement version.
- StereoObservationIndex::ReplaceKeyframe(const StereoFrame&); Rebuild(frames,keyframes); Gather(const vector<int>& selected_points,const vector<int>& keyframes) const -> vector<IndexedObservation>. Gather must emit original keyframes argument order then per-frame observation order; duplicate observations remain separate; ordinary frame factors not introduced. Maintain incremental reverse point→KF observation lists.
- Append optional const StereoObservationIndex* after timing in Bundle signature. Null uses exact old path; enabled path changes only gathering selected historical factors. Retain old selected-point set, variables/fixed-pose rules, residual order/weights/robust loss, iterations, SPARSE_SCHUR, threads2, tolerances and post-outlier filtering. Global EOF BA uses original path.
- New --indexed-local-ba false/reset by --baseline; reject with dense-local BA or replay mode before I/O for this stage. Index upsert after KF insertion/triangulation and before Bundle; update each changed window KF after Bundle outlier removal. Rebuild after accepted loop fusion/canonicalization in this first stage (rare but measured), never every-frame Rebuild disguised as incremental.

- [ ] RED synthetic tests compare full factor references, order, weights, fixed-pose boundary with original scan, including repeated point observations, selected point only in old fixed KF, i==begin, missing/removed observations, frame replacement, alias merge/rebuild and KF list order. Invalid indices reject.
- [ ] Implement index and optional assembly path. Use existing frames/points, no anchor reparameterization or host changes yet, no solver replacement. Preserve original null path for reference.
- [ ] Integration tests solve identical synthetic BA with both paths and compare poses/points plus exact factor inventory before/after outlier removal; add counters proving no full historical observation traversal per ordinary indexed build beyond affected records.
- [ ] format/check/build/new+affected tests, task-scoped independent review. Record index update/build/solve costs so speedup is not achieved by moving work outside measurement.
- [ ] Freeze final factor identity, short400 sync control vs indexed sync only addition --indexed-local-ba; both new unique cases share this binary. Task1 short diagnostic logs remain separately named historical diagnostics. Require same400 coverage and no correctness loss. Full release requires short frontend gain or measured BA assembly/lookup savings with exact factor inventory that justify testing the growing-history case; record rationale before full. Run one full indexed-off control followed by one full indexed-on candidate with original evaluation plus online. No data/config changes.

### Task 4: Accept/revert, regression, and stage-B handoff

- [ ] Main compares candidate to current full synchronous control: original six RMSE and online1m translation/rotation no worse, improved frontend execution including index maintenance. Strict comparison, no epsilon auto-waiver.
- [ ] If invalid/ineffective, preserve artifacts and revert only Task3 factor to Task1 source checkpoint (no git reset); log failed hypothesis. If effective, complete full regression with actual total count before acceptance; no benchmark in parallel.
- [ ] Retain Task1 useful diagnostic feature independently of index factor outcome; no claim it accelerates estimation. Physically archive accepted code and preimages, source identity, failure evidence.
- [ ] Write dependent stage-B implementation plan from approved spec using proven index/bridge interfaces. Review math/protocol seams as main, delegate C++ to Luna, continue without new approval. Persist exact task ownership and do not repeat old failed factors. At final integration ROOT transfer only approved paths with preimage SHA check, format/check/build/relevant tests.
- [ ] Keep task_plan/findings/progress current, final report actual skills/models/metrics/failures/next actions. No push/deploy or KITTI until MH01 realtime condition met.
