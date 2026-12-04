# M3 model-aware multiview refinement

**Goal** — Cover the existing-point portion of legacy multiview with a bounded model-aware owner update.

**Architecture** — Select recent supporting views through the shared neighbor policy. Refine only point positions with fixed cameras, measured pixels and existing whitening. Publish a validated point patch through the same owner token. No observation or pose updates are part of this operation.

- [x] Add a controlled fixture for real pinhole and raw factors, agreement and degeneracy rejection, immutable observations, budget and stale-write checks.
- [x] Register the implementation and wire `--model-multiview` as a separate opt-in mode. Reject using it with legacy `--multiview` or archive replay. Add refinement counters to the maintenance log.
- [x] Compare legacy and new controls on the same dataset prefixes and run the raw path. Use functional regression and existing-point objective evidence. Preserve legacy until there is evidence for an equivalent replacement under the full acceptance settings.

The first pass does not combine point refitting with cross-keyframe creation, association or fusion in the benchmark. Production flags default off.

## Batch scan reuse and prefix comparison (2026-11-22)

The per-batch observer-frame lookup is shared by every candidate point. A frame's observations are scanned once, and later candidates reuse the retained point-to-observation links. The scan budget and the 128-point cursor stay unchanged.

On the same frozen MH_01 archive the single-batch audit changed model refinements from 1/8/2 to 27/31/25 at 20/80/160 keyframes. Observation scans changed from 23,738/23,765/23,948 to 16,921/8,091/7,432. The model lost no original inlier in either build; legacy retriangulation lost 286/359 at 80/160 keyframes. Over the complete 240-frame prefix, refined points changed from 403 to 2,884 (MH_01) and 1,382 to 3,290 (raw fisheye); observation scans changed from 2,405,128 to 1,115,124 and from 4,157,617 to 837,654. The per-batch cap is now reached at 32 refined points. Refined geometry feeds tracking, so keyframe cadence can differ between runs; the frozen-map audit above is the controlled comparison and the prefix counters are integration evidence.

| MH_01, 240 frames | ATE cm | adjacent translation RPE cm | adjacent rotation RPE deg |
|---|---:|---:|---:|
| Control | 0.48869 | 0.12788 | 0.016030 |
| Legacy `--multiview` | 0.49756 | 0.13079 | 0.014738 |
| `--model-multiview` | 0.48869 | 0.12336 | 0.010480 |

Raw fisheye has no ground truth in this dataset. Control and model both completed 240 frames; model refined 3,290 points. Legacy `--multiview` is rejected in raw mode, while `--model-multiview` runs the same model-aware path for both camera modes.

Artifacts: `results/m3-model-multiview-261122.gmCHJP/` (pre-cache runs), `results/m3-model-multiview-cache-261122/` (cached runs, evaluation JSON, frozen-map audit, reproduction commands).

## Full-sequence validation (2026-11-22)

MH_01 completed 3682/3682 frames for control, legacy and model. Model used temporal local BA with global BA disabled for isolation.

| MH, 3682 frames | online ATE cm | final ATE cm | model refined |
|---|---:|---:|---:|
| control | 2.14964 | 2.16714 | 0 |
| legacy `--multiview` | 3.58779 | 3.63541 | 0 |
| model run 1 | 2.97628 | 2.98900 | 22,695 |
| model run 2 | 3.10413 | 3.11758 | 23,298 |
| model run 3 | 3.59217 | 3.60061 | 22,782 |

Before the stale-BA ordering fix, model was better than legacy but worse than control, and 2 of 3 runs exceeded 3 cm (range 0.61 cm). With production settings (two global BA passes), control final ATE was 3.09814 cm and model final ATE was 4.29672 cm; post-global ATE was 3.00951 and 4.20822 cm respectively. Raw model completed 1927/1927 frames in all three runs, refining 39,256/39,437/39,244 points, but raw has no ground truth.

The extended frozen-map audit on the full control map shows model lost zero original inliers at 20/160/320/640/960/1177 keyframe prefixes; legacy lost 184/3030/1934/2351/902 at the longer prefixes. Model is point-safe.

### Ordering follow-up (2026-11-23)

After draining local BA before M3 maintenance, model stale fell from 42% to 5–7%. Full MH_01 no-global results: 2.2330 / 2.1753 / 2.0235 cm over three runs, all below 2.24 cm (range 0.21 cm). Model is now at control level. Production final is 3.3092 cm, still above 3 cm, so the remaining problem is global BA rather than model refinement.

Legacy remains available and is not retired. M3 flags stay default off. Evidence: `experiments/m3-full-validation-261122/` and `experiments/m3-order-fix-261123/`.
