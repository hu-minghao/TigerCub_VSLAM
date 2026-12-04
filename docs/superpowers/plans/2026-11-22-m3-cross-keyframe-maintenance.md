# M3 cross-keyframe creation and local fusion

**Goal** — Create metric landmarks from two actual keyframe observations and combine duplicate landmarks without breaking the observation index or stable IDs.

**Architecture** — A bounded frontend cache keeps unassociated feature patches/images for recent keyframes. Shared neighborhood ranking selects candidates. The owner revalidates and atomically stages observations for two frames, stable point slots and birth provenance. A separate conservative fusion boundary rewrites formal observer IDs and publishes an immutable alias revision.

- [x] Verify real cross-frame feature matching and model-aware ray geometry, including no usable parallax and raw rear bearings.
- [x] Atomically commit two measured mono observations and a new point, or preserve the map on invalid/stale input. Check exposure, covariance provenance and index.
- [x] Add bounded local duplicate candidates and atomic conflict-checked fusion. Publish aliases to tracking, diagnostics and descriptor export.
- [x] Wire separate opt-in flags and work counters. Run compact fixtures and real pinhole/raw experiments for each factor.
- [x] Compare previous multiview functionality and record what can retire only after validation.

The three experimental options default off. Local fusion is scoped to nonloop, live sessions during validation. Existing multiview adjusts known point geometry and remains available until the replacement covers that behavior as well.

The opt-in switches are `--cross-keyframe-landmarks`, `--cross-keyframe-association` and `--local-landmark-fusion`. Association is a separate commit: LK supplies the current left measurement, the owner requires a formal, inlier host link to the existing live point, and the current map point count stays fixed. All three use the shared neighborhood scorer. The pipeline maintains the new current keyframe before submitting its BA job. It records separate counters and cursor positions in landmark_maintenance.csv.

Format, format-check, full build and 13 focused tests passed. The fixtures exercise measured pixel vs projection initialization, distinct bindings and retained exposure, exact token rejection, same-frame collision and inconsistent factor rejection, and immutable old and newly canonicalized snapshots.

All eight 240-frame runs completed and passed the independent prefix evaluation. Each used temporal local BA with global BA disabled. Each intervention trial enabled only its named flag.

| Sequence | Control ATE | Creation | Association | Fusion |
|---|---:|---:|---:|---:|
| MH_01 | 0.487 cm | 1853 points, 0.503 cm | 1858 links, 0.475 cm | 1 pair, 0.483 cm |
| Raw fisheye | No ground truth | 729 points | 620 links | 1 pair |

The MH creation quality report lists exactly 1853 cross-keyframe origins. The MH fusion report has 7672 raw slots and 7671 representatives. Prefix ATE is only a smoke result. Archives retain their existing format and the local alias revision remains session-local.

Legacy compatibility audit: the existing `--multiview` feature refits an already-mapped point from three or more existing views. The new cross-KF creation, association, and duplicate fusion paths cover different operations. The `--model-multiview` slice now covers the existing-point operation with fixed cameras, shared neighborhood ranking and bounded owner writes. On the 240-frame MH_01 prefix it refined 2,884 points (control 0.48869 cm ATE, model 0.48869 cm, legacy 0.49756 cm; adjacent rotation RPE 0.016030, 0.010480 and 0.014738 deg respectively). The raw fisheye path completed with 3,290 refined points, whereas legacy `--multiview` is rejected in raw mode.

The legacy flag still must remain and is not retired or deleted: full-sequence evidence does not show an equivalent replacement.

## Full-sequence validation (2026-11-22)

All paths completed 3682/3682 MH frames and 1927/1927 raw frames with exit 0 and evaluator `functional_passed=true`. MH used temporal local BA with global BA disabled; raw has no ground truth.

| MH, 3682 frames | online ATE cm | final ATE cm | created | linked | fused |
|---|---:|---:|---:|---:|---:|
| control | 2.14964 | 2.16714 | 0 | 0 | 0 |
| creation | 3.35307 | 3.37239 | 17,324 | 0 | 0 |
| association | 4.02143 | 4.05555 | 0 | 20,991 | 0 |
| fusion | 2.05730 | 2.07381 | 0 | 0 | 1 |
| maintenance | 3.37333 | 3.38776 | 17,194 | 23,333 | 7 |
| all | 3.22267 | 3.24698 | 17,221 | 23,211 | 6 |

Creation and association both degrade full-sequence ATE; fusion does not recover the loss. Fusion candidate-to-commit ratio is 1/1226 on MH alone and 7/1456 in maintenance, while raw is about 10% (145/1427, 100/917, 79/851). The 2 cm candidate distance plus strict support/consistency gates make MH fusion ineffective. Fused counts match published aliases exactly (MH 7/6, raw 100/79), and `canonical_points = raw_points - alias`.

Raw full-sequence runs: creation 9,373 points, association 6,413 links, fusion 145 pairs, model 39,256 refinements, maintenance 8,697/8,462/100, all 8,174/7,474/79. All completed without tracking failure.

With the original ordering, full-sequence precision failed for creation, association, maintenance and all. All four remained default-off experiments; repeated stability was not pursued for those rejected paths. Evidence: `experiments/m3-full-validation-261122/` (`findings.md`, `summary.json`, `results/`).

### Ordering follow-up (2026-11-23)

The failures above were traced to local BA feedback being applied only after M3 maintenance had changed `geometry_generation`. `ApplyCommittedFrameUpdates` now drains a finished BA result before maintenance. Full MH_01 no-global results after the fix:

| run | stale/submitted | final ATE cm |
|---|---:|---:|
| control | 0/1129 | 2.1795 |
| creation | 165/1135 | 2.1563 |
| association | 100/1112 | 2.2435 |
| maintenance | 170/1120 | 2.2708 |
| all | 141/1123 | 1.9515 |

Every path is now at control level, and `all` is 1.95 cm. Production global BA still fails for the combined path: control 2.6813, model 3.3092, all 3.6437 cm. The remaining bottleneck is global-BA weighting/selection of the added mono/weak observations, not the stale-BA ordering. All flags remain default off. Evidence: `experiments/m3-order-fix-261123/`.

Both combined 240-frame runs also passed evaluation. MH_01 committed 1871 new points, 2166 links and 3 fusions; prefix ATE 0.507 cm. Raw fisheye committed 721 new points, 858 links and 4 fusions. All ten data runs and all 13 focused tests passed; outputs are under `results/m3-maintenance-261122.gQvdum/`. This is integration evidence for the opt-in paths, without a default change.
