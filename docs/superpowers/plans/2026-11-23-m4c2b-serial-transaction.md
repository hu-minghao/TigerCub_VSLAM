# M4c2b serial frame transaction

## Goal

Make the dedicated local mapping worker a stable long-term architecture without
changing estimator accuracy. The previous split (`CommitTrackedFrame` RPC then
cycle RPC) failed because a local BA result could finish between the two, and
draining before commit invalidated the tracking source token. Precision is a
regression guard, not the objective.

## Why the split failed

- The frontend tracks against snapshot S.
- The worker may finish a BA job computed against S before the commit.
- The commit changes geometry; the cycle then drains BA and rejects it as stale.
- Draining before commit applies the BA result, but the frame's source token S
  is then older than the map. Rebasing the token made the all-path worse
  (2.67→2.87 cm) because the frame pose/feature support was never validated
  against the new geometry.

The fix is not another ordering tweak; it is an explicit transaction and an
old-snapshot compatibility contract.

## Target architecture

One worker-owned frame transaction:

```
PrepareTrackingSnapshot:
  drain finished local BA
  apply queued legacy corrections / maintenance retirements
  publish immutable snapshot S

Frontend:
  track frame against S
  compute keyframe demand using S
  prepare seeds if needed
  send CommitFrame(value payload, source=S)

CommitFrame (worker, one serial entry):
  accept old-source frame under the compatibility contract
  admit/process keyframe, or commit ordinary
  run M3 maintenance and local BA submit
  drain only results that are newer than the transaction
  publish committed snapshot S'
```

The frontend never holds a backend/view. Hooks and output use value copies or
snapshots on the frontend thread.

## Old-snapshot commit contract

A frame tracked against snapshot S may be committed after the worker advanced
geometry, provided:

1. S belongs to the current session and is an ancestor of the current token.
2. Every frame observation references an existing, non-retired point after
   canonicalization.
3. Frame id/timestamp are monotonic and the frame is not already committed.
4. The frame's measurement bindings are valid for the current calibration/noise
   session.

If these hold, the worker rebases the frame's source token to the current token
and records `old_snapshot_commits`. It must not silently accept missing points,
same-frame duplicate points, or a frame from a future/foreign token.

If the frame was tracked against geometry that has since changed substantially,
the commit is still accepted (the pose is refined by the next local BA), but the
worker reports the rebase for diagnostics. This is the intended asynchronous
compatibility, not a fallback hidden as the latest result.

## Ownership

- Worker: backend, landmark manager/selector, BundleWorker, LocalBaScheduler,
  keyframe event stream, M3 maintenance, local BA.
- Frontend: tracking, keyframe policy/seed preparation, telemetry, output,
  GUI/CLI hooks. Hooks run on the frontend thread; the worker publishes values.
- Legacy loop/pose-graph corrections are value messages applied serially at
  `PrepareTrackingSnapshot`, never through a shared write view.

## Queue and cancellation

- Bounded input queue. `CommitFrame` is mandatory: full queue returns
  `RetryRequired`, never drops an admitted keyframe or ordinary frame.
- Optional maintenance may be skipped under its existing budget and reported.
- Cancel and drain are checked between transaction phases. A cancelled frame
  produces a terminal result and appends no IDs.
- Shutdown drains/cancels the current transaction, resets the worker-owned
  event stream on the worker thread, then joins.

## Migration slices

1. [x] Add the old-snapshot compatibility contract and tests in the backend.
2. [x] Add `PrepareTrackingSnapshot` and `CommitFrame` transaction messages; run
   them in a test harness with initialize/ordinary/keyframe/drain/shutdown.
3. [x] Switch `ProcessEuroc` to the transaction and use the old-snapshot
   contract. Keyframe policy/seed preparation, initialization description,
   tracking hook and support log now run on the frontend; the worker commits
   prepared proposals/ordinary frames.
4. Move legacy loop/pose-graph corrections to value messages. [open]
5. [x] Remove the frontend second BA scheduler (M4d); the worker owns the only
   BundleWorker/LocalBaScheduler. Queue-full/retry/drain/shutdown lifecycle is
   covered by tests. Legacy loop/pose-graph value messages and frontend hook
   migration remain.

## Status (2026-11-23)

Steps 1–2 and 3a are implemented: ancestor-source admission/ordinary commit,
`PrepareSnapshot`/`CommitFrame` transactions, pre-commit drain and feedback
reporting. They are opt-in; full control validation passed (2.073 cm, raw
1927/1927). Production uses the dedicated worker transaction. Step 4 serializes local BA at
the frame boundary: full MH/raw validation has stale 0 and control/model/all
ATE 1.942/2.085/2.038 cm. Steps 5 and hook-thread migration remain.

## Acceptance

- No frontend backend view access; hooks run on the frontend.
- Old-snapshot commit contract tests: ancestor accept, foreign/future reject,
  missing/retired point reject, duplicate frame reject, rebase counter.
- Queue-full retry, cancel/drain/shutdown tests.
- MH control/model/all and raw full sequences: no precision regression versus
  M4b/M4c2b1 (control 2.07 cm, model 2.05 cm, all 2.13 cm); stale not higher
  than M4b.
- Format, format-check, build and related tests pass.

## Rejected shortcut

Do not re-add a pre-commit drain without the compatibility contract. It breaks
the tracking source token and already produced 2.87 cm all-path.
