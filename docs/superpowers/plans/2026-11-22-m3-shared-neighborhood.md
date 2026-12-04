# M3 shared keyframe neighborhood

**Goal** — Share bounded geometric neighborhood scoring between local BA and optional local map tracking.

**Architecture** — The scorer accepts bounded chronological candidate keyframes and point-specific world reference evidence. It returns distinct common-point support, parallax ordering and temporal fallback as ranked IDs. Each consumer retains its own candidate source, scan budget, and admission rules. The current linked worktree is the implementation workspace.

- [x] Extract BA's score and deterministic order. Keep its free-observer connectivity, work budgets, gauge and frame set. Run the existing BA membership and solver regressions.
- [x] Rank eligible cached tracking hosts by covisibility and world-ray baseline when optional local map tracking is enabled. Keep zero-common hosts as fallback. Preserve matching/validation and projection budgets. Test in both camera modes with a newer low-overlap decoy competing for a small projection budget.
- [x] Register the module, format, build, and run focused and dataset regressions. Keep legacy multiview and defaults. Cross-keyframe creation and local fusion are separate M3 slices.

Tracking scores only frames and points already in the immutable snapshot. Tracking uses current accepted observation IDs, resolves aliases via the snapshot, and retains its own 0.3–4 s image age window. BA uses the most recent retained free observation for each point. No condition uses camera-local positive z as a proxy for shared visibility.

M2 checkpoint `d9481eb` precedes this batch. Format, format-check, full build, BA neighborhood/solver, local projection, snapshot tracking, frame tracking, raw pipeline and backend load pipeline passed. The decoy fixture initially failed with the newest-first production host traversal, and passed in rectified and raw modes after priority integration.

On the frozen MH_01 online archive, 12 keyframe prefixes and both temporal and covisibility policies gave byte-identical membership and scan count outputs before and after extraction. The comparison included active/fixed boundaries, frame and point IDs and observation ordinals. SHA-256 for both outputs is `096b72ebbd3180c5e7c405d3c76170bbf6f32904e32765a4b283f321a6d40f41`.

The real 240-frame MH_01 and raw fisheye prefixes ran with `--local-map --ba-neighborhood temporal --no-global-ba`. Both completed and passed the evaluator. Local map observation additions were 7071 and 107 respectively. The MH final prefix ATE was 0.467 cm. Artifacts: `results/m3-shared-neighborhood-261122/`.

The following full-sequence validation exercised the shared scorer through BA, tracking, cross-KF maintenance and model refinement. Control completed three MH runs at 2.073–2.167 cm final ATE; the experimental creation/association/model paths are reported separately and are not accepted for defaults. The global five-run production acceptance remains a separate campaign. Evidence: `experiments/m3-full-validation-261122/`.

The next M3 slice needed a bounded keyframe payload for unassociated features and a separate two-view candidate type; `KeyframeProposal` alone would lose the second-frame observation and provenance. That slice is implemented in `2026-11-22-m3-cross-keyframe-maintenance.md`: the owner stages the two observations and the point slot together, and the shared ranker selects history for this consumer with its own scan limit.
