# Stability Recovery Implementation Plan

> For agentic workers: REQUIRED SUB-SKILL: subagent-driven-development or executing-plans. Implement task-by-task.

Goal: repair demonstrated tracking/promotion failure and diagnose/fix MH final-refinement failure with repeatable evidence.
Architecture: keep estimator gates, atomic owner and model/noise contracts; distinguish normal insufficient promotion support from true tracking or consistency failure.
Tech Stack: existing C++17/OpenCV/Ceres/Qt.
Spec: docs/superpowers/specs/2026-11-18-stability-recovery-design.md

## Global Constraints
- No point culling, noise/geometry threshold relaxation, or general catch-and-ignore.
- Functional cpp≤500; register new files in build/format lists; mandatory format→check→build→tests.
- Keep all failed experiments and explicit limitations. User explicitly accepted five full runs per dataset, controlled BA stress and MH online/final ATE <=3cm without relaxed failure gates.

## Review Focus
- Valid tracking but failed promotion preserves ordinary-frame trajectory and all observations.
- Initial failure never creates a first ordinary frame.
- Invalid seeds, source versions, cancellation and allocation failures remain errors and atomic.
- Formal observation index and immutable origins match fallback and later promotions.
- Real raw KB and pinhole routes follow same owner protocol.

## Task 1: Raw insufficient-promotion recovery
Files: local_mapping_backend.h (typed exception), local_mapping_lifecycle.cpp (same validated gate), euroc_keyframe_mapping.cpp (narrow recovery), tests/keyframe_promotion_recovery_test.cpp plus required CMake lists.
- [x] Use saved experiments/stability-261118/raw/caller.cpp as factual pattern; add true CommitTrackedFrame tests. 29 must become ordinary,30 KF; initialization29 fails; invalid tracking/seed/source/cancel propagate; origins/index unchanged for seeds (include28 tracked+1 validseed); next KF succeeds. Test real KB plus rectified route.
- [x] Confirm current real29 test fails with Too few before writing product code.
- [x] Add InsufficientKeyframeSupport runtime_error with tracked/seeds counts, thrown only after existing complete geometry validation at unchanged30 gate.
- [x] Capture only that Process exception; commit original frame ordinary iff initialized and pose_valid and at least15 old observations. Keep all other exceptions and event flushing.
- [x] Mandatory format/check/build/related tests, inspect diff, local commit; independent spec/quality review.

## Task 2: MH PnP consistency recovery
Files: src/extras/vslam_keyframe_localization/stereo_optimizer.cpp, tests/keyframe_pnp_consistency_test.cpp, small versioned failed-frame fixture, required CMake lists.
- [x] Fixed-map30×2 replay reproduced originalpostglobal geometry and0.057s RED fixture.
- [x] Test currentrealTrack on899-pointfixture fails (600claimed→9); addfinitepose and>=600 independentfactory.Inlier support assertions;10orderpermutations;invalidpriorplainITERATIVE fallback;retain<15andinvalid cases.
- [x] Implement internal finite/positive-depth/1.5px actualsupport check on reportedconsensus; only ifactual<15 validate originalrigidpose on sameconsensus viafactory.Inlier2.5 and>=15; ifvalidseedwithit, otherwise one plainITERATIVE false on identical reportedset andsameleftactual15 check. Normalpath andallsubsequentfactors/observations unchanged.
- [x] Re-run trueRED→GREEN andnormal/invalid optimizer tests; mandatoryformat/check/build/focusedregressions, commit onlyTask2files, independentreview.

## Task 3: Stability acceptance
- [x] Fixed-candidate full regressions: 202/202; controlled 8 groups x20 PASS.
- [ ] MH/raw repeated full-sequence runs and controlled BA timing; all results/accuracy/latency retained.
- [x] Evaluate/retain failure, whole-change review PASS; evidence report experiments/stability-261118/acceptance.md.
- Repeated sequence acceptance FAILED at round2 final MH ATE3.076cm; both datasets completed. Three bounded diagnostics produced no accepted change; stop this batch per AGENTS. Five-run/3cm goal remains unmet.
