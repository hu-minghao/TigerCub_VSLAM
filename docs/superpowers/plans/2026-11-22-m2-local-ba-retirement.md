# M2 local BA landmark retirement

Status: withdrawn at the user’s request. This file preserves the failed experiment and is not the current implementation plan.

**Goal** — Retire points with repeated geometric rejection and insufficient remaining support.

**Architecture** — Accepted synchronous and tagged local BA commits provide quality evidence by comparing their formal keyframe links before and after optimization. The owner detaches the last eligible observer in the same indexed write and keeps the point slot. Generic map updates and stale or cancelled BA results provide no quality evidence.

- [x] Exercise a synthetic accepted update with two distinct rejected keyframes and one remaining historical keyframe. Verify stable slots, updated postings, new snapshots and the cause count. Cover one rejection, ordinary support, recent support, fusion and legacy writes.
- [x] Integrate the rule at the local BA owner commit. Limit the initial policy to session-born points in nonfusion mode. Protect frames with fewer than 30 distinct surviving measurements, plus the two newest tracking frames and any surviving ordinary-frame observers. Inspect only affected points and their indexed frames.
- [x] Build, run focused tests, and record real MH_01 and raw-fisheye runs (joint acceptance failed). Report extra quality retirements separately from orphan retirements. Treat ATE as observed regression evidence rather than proof of improvement.

One accepted update must contain rejections in at least two different keyframes. The rule uses the existing model-aware BA inlier decision, with no new residual or depth cutoff. Evidence does not accumulate across updates in this first policy.

Verification so far: format, format-check, full build and 14 focused executables passed. Owner fixtures verify both model paths and no false retirement for the guards above. In a real tagged Ceres worker fixture, two early contradictory row-shift variants left one observation inlier after optimization, so those variants correctly did not cull. The final fixture uses signed rectified disparity inconsistent with any positive depth. Both links are removed by the real solver, the owner detaches the last old link, and the reason count equals one. The production inlier gate was not changed.

MH_01 completed all 3682 frames with the previous production options. Metric SE(3) ATE RMSE was 2.03010 cm online, 2.95210 cm after global BA, and 3.12753 cm after final ordinary-frame refinement. The final metric exceeded the 3 cm target. The candidate and previous 2.68152 cm result are different asynchronous online graphs. The owner reports 0 extra local-BA retirements and 19 orphan retirements, so explicit culling did not remove any point in this run. The dataset run checks for regressions but does not measure an accuracy benefit from the culling policy.

The first raw GUI candidate tracked all 1927 frames and then failed final pose refinement at frame 1201. It was an ordinary frame with 19 observations. Retirement count for this failed run was not published. A standalone control executable bypassing only the new extra retirement step and a candidate diagnostic executable adding only finalization logging both finished. In both, frame 1201 was a keyframe with 34 observations and was exempt from ordinary frame refinement. The diagnostic candidate logged 0 extra local-BA retirements. These runs do not reproduce the original ordinary-frame input or establish its cause. The failure remains in the acceptance record. The first diagnostic compile needed the shared noise pointer rather than its dereferenced value; the correction was confined to the untracked probe.

Artifacts: `results/local-mapping-m2-ba-cull-261122.aOW0z0/`, `results/m2-ba-cull-raw-control-6f_w4c1f/`, `results/m2-ba-cull-raw-probe-l0ubtk88/`. No production noise, tracking, or optimization thresholds were modified during diagnosis.

After withdrawal, format, format-check, the full build and 14 focused tests passed. The rebuilt production CLI and raw GUI test binaries match the SHA-256 hashes recorded before this experiment in `results/local-mapping-m2-quality-261122.m7IXaM/binaries.sha256`. The dataset runs were not repeated after the rollback.
