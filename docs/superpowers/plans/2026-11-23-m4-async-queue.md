# M4 fully asynchronous frame queue

## Goal

Let the frontend submit frame transactions without blocking on each result,
while preserving single-owner map consistency, ordinary-frame order, keyframe
admission compatibility, stale-result rejection and bounded backpressure.

## Current blocker

`PrepareSnapshot` and `CommitFrame` are synchronous transactions. The frontend
waits for each result, so the worker thread is a serial executor rather than a
concurrent producer. The current architecture is stable (stale 0) but not a
fully asynchronous value-message pipeline.

## Proposed pipeline

Frontend per frame:

1. Track against the latest published snapshot (may lag the in-flight commit).
2. Prepare keyframe decision/seeds using that snapshot (already implemented).
3. Submit `CommitFrame` with its source token and a monotonically increasing
   request id; do not wait.
4. Drain `TryTakeResult` each frame. Results carry request id, committed frame,
   token, snapshot revision and admission/fallback status.

Worker:

- Processes commits in submission order.
- Commits against the current map while validating the frame's source token via
  the ancestor contract.
- Publishes a new immutable snapshot after the commit transaction and local BA
  boundary.
- Publishes explicit `Accepted/RetryRequired/Rejected/Cancelled/Failed` results;
  a full queue returns `RetryRequired` and the frontend retries the same value.

## Ordering rules

- Frame timestamps/IDs must be monotonic. The worker rejects gaps and future
  tokens; the frontend retries rather than dropping.
- Ordinary frames may be tracked against an older snapshot, but their commit is
  ordered after all earlier frames.
- A keyframe admission based on an older snapshot is accepted only through the
  old-snapshot commit contract; if its points/observations were invalidated,
  the result is `Rejected`/`RetryRequired` with a reason.
- The frontend must not publish a frame result as final until the worker reports
  it committed; a delayed result is never labeled latest.

## Snapshot publication

- Snapshot revision/geometry generation is monotonic.
- The frontend tracks against a published snapshot, not the live map.
- A snapshot may lag the latest commit; the lag is recorded. The next prepare
  publishes the latest post-BA snapshot.

## Backpressure and bounded queues

- Input queue bounded; mandatory frames are never dropped. Full queue returns
  `RetryRequired`; optional maintenance may be skipped and reported.
- Result queue bounded; the frontend drains every frame. If the result queue is
  full, the worker must apply backpressure rather than discard committed
  results.
- One in-flight commit per source frame id; duplicate submissions are rejected.

## Cancel, drain, shutdown

- `Cancelled` is a typed control-flow result (already implemented).
- Cancel targets a request id/ticket; the worker checks it between phases and
  publishes a terminal result without appending IDs.
- Drain waits for all accepted commits, applies BA, publishes final snapshot and
  results, then closes.
- Shutdown rejects new work, drains/cancels according to the run's cancel flag,
  resets worker-owned event streams on the worker thread and joins.

## Test plan

- Two-frame lookahead: track frame N+1 while commit N is in flight; verify no
  frame loss, ordered map IDs, and correct source-token rebasing count.
- Queue full: mandatory commit returns retry; retry succeeds; optional
  maintenance skipped is reported.
- Stale/foreign/future source rejection and retry.
- Result queue backpressure: no committed result is dropped.
- Cancel in pre-admission, admission, process and cycle phases.
- Drain/shutdown with pending commits and pending BA.
- MH control/model/all and raw full sequences: precision not worse than the
  synchronous architecture (control 1.9422, model 2.0846, all 2.0384 cm) and
  stale/retry counters reported.

## Migration slices

1. [x] Non-blocking `TryTakeResult` and result polling tests. Production
   remains on the synchronous transaction path.
2. [x] Add request ids to prepare/commit messages and result routing. A queued
   initialize+prepare submission test proves one-in-flight routing.
3. [x] Pipeline the next PrepareSnapshot behind the current frame output
   (guarded by no async session/aliases). Full MH/raw validation matches the
   synchronous results exactly; elapsed improved slightly.
4. [x] Validate the two-commit/old-source lookahead protocol. Frontend
   two-frame tracking is blocked by point ownership: a pre-commit snapshot omits
   the current commit's new points, and `FrameTracker::Process` also requires the
   snapshot reference frame. True lookahead requires a new tracking contract
   carrying latest committed point values, plus an explicit accuracy tradeoff.
   Do not retry on the current model.
5. [x] Bound the result queue and add backpressure (capacity 8) with tests;
   no committed result is dropped.
6. Switch production and run the full matrix.

## Non-goals

- Do not change estimator, triangulation, BA objective or noise.
- Do not remove the synchronous transaction fallback until the async path has
  equivalent full-sequence evidence.
