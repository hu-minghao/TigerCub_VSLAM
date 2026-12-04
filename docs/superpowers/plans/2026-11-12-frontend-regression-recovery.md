# Frontend Regression Recovery Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development task-by-task.

**Goal:** Remove history-growing frontend stalls and restore independently verified online/final trajectory quality without weakening ownership or version guards.
**Architecture:** Trusted local-BA result application validates its actual write set; arbitrary legacy writers remain fully guarded. Opt-in finish-stage snapshots localize estimation regression. Compatibility changes are tested singly after evidence.
**Tech Stack:** Existing C++17/OpenCV/Eigen/Ceres/Qt/CMake and Python evaluation.
**Spec:** docs/superpowers/specs/2026-11-12-frontend-regression-recovery-design.md

## Global Constraints
Preserve external huminghao/vslam worktree and all uncommitted F2/F3. No commits/push/merge. C++17,functionalcpp<=500; source/format registration. Orderedformat/check/fullbuild-j2/scopedtests. Real RED before product changes. Root-only real data/fullsuite, max10onefactortrials/3no-progress stop. Raw physicalpixels and calibration/noise/version guards unchanged. Original results immutable.

## Review Focus
- Trusted feedback cannot bypass stale/foreign/duplicate checks or owner-thread/failure fence.
- No-op feedback does not advance geometry generation; changed accepted feedback advances once, accepted KF terminal cancellation still drainable after failure.
- Unrelated history must not be revalidated/restamped; modified selected observations and points still validated, malformed/nonfinite feedback fences safely.
- Timing includes both boundary and before-submit feedback plus full snapshot construction; no input pause accidentally counted as compute.
- Intermediate diagnostic snapshots remain distinct from completed final runs and stage instrumentation is default-off without numeric changes.

### Task1: trusted bounded feedback commit and complete timing
Files: modify bundle_worker.h/.cpp, local_mapping_backend.h,local_mapping_feedback.cpp,euroc_pipeline_updates.cpp, frontend_telemetry.h/.cpp; relevant tests/new feedback-validation test and CMake registrations as needed.
Interfaces: BundleSubmitMetrics carries actual merged frame_ids/point_ids and validation work counts; arrays concatenate/deduplicate only applied jobs. LocalMappingBackend::ApplyBundleFeedback keeps external signature but uses private guarded commit instead of generic legacy callback; ValidateFrame selected frames, finite selected points, no Stamp (no introduced observations). Counts are actual owner work, not configured limits. Ordinary anchor bookkeeping unchanged and disclosed. Pre-submit Apply wrapped in Measure(kLocalBa); add kSnapshot stage before kUnattributed with same count/name order.
- [ ] Read owner/worker/selection/factory/camera/test dependencies.
- [ ] RED real completed BA with large unrelated valid history and counting camera: validation unproject count independent of unrelated historical observations; exact applied frames/points and numerical result same as deterministic pre-fix merge. Add invalid selected result/fence and retain stale/foreign/duplicate/no-op/lifecycle tests.
- [ ] Implement narrow path and timing; no numeric strategy edits.
- [ ] format,format-check,fullbuild-j2,scopedtests including versioned BA/owner/snapshot/raw/runtime/profile; report exact commands/exits and source hashes to experiments/frontend-regression-261112/task1-report.md. No data runs/commit/agents.
- [ ] Independent scoped review and fix verified findings; root raw500/1927 comparison under identical config, record history growth and actual workload.

### Task2: finish-stage evidence and stage-specific evaluator
Files: euroc.h,euroc_cli.cpp,stereo_pipeline_config.cpp,stereo_run_summary.cpp,euroc_pipeline_finish.cpp; new helper if cpp size warrants; tests/CMakeLists/root lists; experiments/frontend-regression-261112/evaluate_run.py.
Additional Task2 interface: new FrontendPublicationLog helper .h/.cpp if appropriate: enabled by diagnostic flag, BeginFrame receives steady frame-start and before_frame wait duration; Record consumes const TrackingResult and logs scalar pose/status/version/monotonic publication data without retaining observations. Logs early_tracking.csv/tum and publication.csv; existing online_odometry remains post-mapping output. Hook normal and initialization paths exactly once, preserve consumer exception/Lost semantics. Use existing row writer for coordinate conversion, with explicit invalid-pose handling (never fabricate valid=1 on Lost). Test stage distinction, valid flag, all timestamps, nonnegative timing, pause exclusion and no duplicate callbacks. Register files in CMake.

Interface: StereoConfig::record_optimization_stages=false and --record-optimization-stages. Optional stage output names pre_global/post_global/post_refine/post_joint/post_inertial; stage trajectories follow current physical output convention and sidecar identifies intermediate stage/session/calibration/noise. Standard run/progress/trajectory unchanged. Existing --save-map serializes pre-global map for MH replay; no new raw archive capability.
- [ ] RED fixture verifies exact stage order, default no outputs, all input timestamps, unchanged final trajectories under instrumentation with BA off; CLI parses and run summary records flag.
- [ ] Implement and write evaluator separating immutableonline,pre-final,eachstage,final plus frontend latency/publication metrics. Evaluator rejects missing required output, nonfinite pose, coverage loss; does not conflate intermediate with final run success. Syntax+fixture tests.
- [ ] format/check/fullbuild-j2/scopedtests and independent review, report task2-report.
- [ ] Root MH3682 profile+online+stages+save-map; evaluate and archive source/config. Matched F1 baseline in isolated /tmp git archive/build, serialized runs. No old user artifacts overwritten.

### Task3: evidence-selected single-factor compatibility correction
Before each implementation, root records predicted observable effect, exact scope/interface and RED case in this task's appended brief; code tasks cannot begin with unspecified behavior. Candidate order: unneeded observation reordering, extra KF criteria, BA boundary/residual selection; actual stage evidence may prove another direct bug first. Each candidate starts from accepted source, one variable changed, format/build/tests/review then same-data evaluation, keep/discard with recorded source identity. Restore only own experimental files after proving no concurrent edits, never git-reset existing user work. Stop10trials or3consecutive no-progress; no metric threshold relaxation.
- [ ] Localize failing stage and choose factor.
- [ ] Implement/test/review chosen factor and record numerical/latency outcome.
- [ ] Restore or retain based on metric gates; repeat only with evidence.

### Task4: final verification and handoff
- [ ] Freeze accepted source/binary; fullCTest using cmake -E chdir build ctest --output-on-failure.
- [ ] MHfull immutableonline+pre/final metrics, rawGUI1927+explicitrawlocal100,KITTI100; same-config F1 timing comparison, publication intervals and P95/P99; lifecycle/version/binding/budget correctness according to declared policy.
- [ ] Independent whole change review, scoped fixes only; finaldiff-check and identity verify.
- [ ] Update task_plan/findings/progress/acceptance and report skills, all rulings/costs, failed trials, residual limitations. Leave worktree uncommitted.

### Task3 R2 latency-only brief
See .superpowers/sdd/2026-11-12-frontend-regression-recovery/snapshot-cost-brief.md. Evidence: R1raw500 snapshot mean41.99ms. Add trusted-owner-only capture, retain public full validation, exact selected values/order and all context/ownership guards. No estimator or budget changes. Actual camera RED/GREEN plus owned-copy parity/lifetime and generic invalid input tests; ordered checks and independent review, then root raw500. MH precision localization uses previously frozen Task2 binary concurrently with source editing; heavy build waits until data run completes.

### Task3 R3 precision compatibility brief
See .superpowers/sdd/2026-11-12-frontend-regression-recovery/observation-order-brief.md. Preserve source observation order only when no source observation is dropped; grid membership/point-call order and truncated emission unchanged. Existing R1 maperror reproduced by F1 finisher, graphconnected; this is a candidate, not proven cause. R2 reviewed/frozen with realrawprefiximprovement; fullR2MH runs frozen binary before R3build. Isolated singlefactor RED/GREEN, ordered verification, freshreview and samefullMH comparison.

### Task3 R4 positive budget probe and default landing
R3orderfailedfinalrefine3331 and wasexactlyrestored/reviewed toR2. Single runtimecap24000 reducedfullMHfinalATE.205156→.038256m/RPE.038400→.010357m, online.028060→.021771m, meandurationessentiallyunchanged. Land ONLY default12000→24000 perba-default-brief.md, withreal18x1200fixedresidualstarvationRED/GREEN, metadata/CLIoverride tests, orderedchecksandfreshreview. FinaldefaultfullMH stillrequired; default24knotuniversallynonbinding. Thisiscontinuationoftrial4factor, notadditionalestimatorchange.

### Final execution record (2026-11-13)
Tasks1–3 implemented/tested/reviewed; R3 experiment rejected and exactly restored. Task4 batch verification complete:181/181, finaldefaultMHfull, rawGUI1927 withserializedF1control, rawlocal100, KITTI100. Additional prefix-helper bug fixed through RED/GREEN20normal/-O andindependentreview, originalfailedreportpreserved; C++/binaryidentitiesunchanged. See experiments/frontend-regression-261112/acceptance.md for task reports, allrulings/costs, coverage limits and measured residual old-version ATE/latency differences. Exact old-version equivalence remains OPEN, not claimed from functionalPASS. No commits/pushes.
