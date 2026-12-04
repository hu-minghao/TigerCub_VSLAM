# M4c: dedicated worker thread and value-message protocol

## Goal

Run `LocalMappingWorker` on its own thread. The frontend sends value messages
and consumes immutable snapshots, admission results and feedback events. It
never calls `LocalMappingBackend::Read`, `ApplyLegacyUpdate`,
`ApplyBundleFeedback` or any write view.

## Thread ownership

- The worker thread constructs and destroys `LocalMappingBackend`,
  `LandmarkManager`, `LocalMapSelector`, `BundleWorker` and the local optimizer.
  The backend constructor's owner-thread check must see the worker thread.
- The frontend never holds a backend pointer or reference.
- `BundleWorker`'s solver threads remain private to the worker.
- Construction returns only after the worker publishes the initial empty
  snapshot and is ready to accept the first frame.

## Messages

All messages are by value and own their payload (no borrowed map views).

Frontend to worker:

- `InitializeFrame { StereoFrame frame, StereoImages images }` for frame 0.
- `TrackedKeyframe { KeyframeProposal proposal, uint64_t request_id }`.
- `CommitOrdinary { StereoFrame frame, LocalMapToken source, uint64_t request_id }`.
- `ApplyCorrection { LoopCorrection correction, uint64_t epoch, uint64_t request_id }`.
- `Cancel { uint64_t request_id_or_ticket, reason }`.
- `Drain { completion }`.
- `Shutdown`.

Worker to frontend:

- `Ready { LocalMapToken initial_token, snapshot }`.
- `Admission { request_id, KeyframeStage stage, optional ticket, reason, token }`.
- `Committed { request_id, frame_id, keyframe, token, snapshot_revision }`.
- `CorrectionApplied { request_id, epoch, token, snapshot_revision }`.
- `FeedbackEvents { vector<MapFeedbackEvent> }`.
- `Failure { reason }`.
- `Drained {}`.

Snapshots are `shared_ptr<const LocalMapSnapshot>` published after a commit or
correction. A snapshot is immutable; its token carries session, revision,
geometry generation, reference frame/time, calibration and noise version.

## Bounded queues

- A single ordered input queue, capacity fixed at construction (default 2).
- Ordinary commits and tracked keyframes are mandatory: when the queue is full,
  the frontend receives `RetryRequired` and retries the same value later. It
  never drops an admitted keyframe or an ordinary frame.
- Optional maintenance work is scheduled inside the worker's keyframe cycle and
  may be skipped under its existing budgets; a skip is reported in
  `landmark_maintenance.csv` and feedback events.
- A full queue must not report an older snapshot as the result of a newer
  request. Each result carries its `request_id` and token.

## Keyframe admission

- The frontend proposes from the latest published snapshot and includes its
  source token.
- The worker validates the source token against its current map. An ancestor
  token is accepted only if the proposal's frame IDs/observations still match;
  otherwise the worker returns `RetryRequired` and the frontend re-proposes.
- Admission, cancellation and processing remain worker-owned. The frontend
  stores the latest admission terminal state by ticket.

## Ordinary frame ordering

- Ordinary frames are committed in timestamp order; the worker rejects gaps and
  returns `RetryRequired`.
- The worker returns the committed pose and `from_anchor` result. The frontend
  publishes the same online/global output semantics as today.
- Tracking uses the latest published snapshot; if its revision is older than
  the last committed keyframe, the frontend may continue on that snapshot and
  record the lag. It must not read the live map.

## Initialization

- Frame 0 is sent as `InitializeFrame`; the worker publishes the initial
  trackable snapshot and the first point set before accepting frame 1.
- The frontend waits for `Ready` and must not start ordinary tracking without a
  snapshot.

## Global loop correction

- Loop detection/PGO may stay in its own backend, but the correction is sent as
  a value message.
- The worker applies corrections serially at a frame boundary, after draining
  local BA and before the next keyframe cycle. It rejects stale epochs and
  returns a new token/snapshot revision.
- The frontend never writes corrected poses through a shared view.

## Cancel, drain, shutdown

- `Cancel(request_id/ticket)` is checked at tracking/BA checkpoints inside the
  worker. A cancelled frame produces a terminal `Failed/Cancelled` result and
  does not append map IDs.
- `Drain` waits for the queue to empty, the current solve to finish, feedback to
  be applied, and optional maintenance to be retired or skipped.
- `Shutdown` stops acceptance, drains or cancels according to the run's cancel
  flag, joins the worker thread, and then destroys the map.
- A worker exception fences the map and publishes `Failure`; later messages are
  rejected. No result is reported as latest after a fence.

## GUI, CLI and tests

- Production GUI and CLI use the same threaded worker. No second mapping path.
- Tests may construct the worker in synchronous mode: `Submit` then `RunOnce`
  or `Drain` on the calling thread. The same message and cycle code is used;
  only the thread driver differs.
- Add tests for queue-full retry, admitted-keyframe preservation, stale
  proposal retry, ordinary order, snapshot immutability, correction ordering,
  cancel/drain/shutdown and worker exceptions.

## Migration order

1. Worker thread + initialize/ordinary/keyframe messages; frontend uses
   snapshots and admission results. Keep global loop and pose graph on the
   existing frontend path behind a serialized correction message adapter.
2. Move global loop/pose-graph correction to value messages.
3. Remove all frontend backend pointers and the second BA scheduler.

## Status (2026-11-23)

M4c1 implemented: value message types and a bounded FIFO queue with explicit
retry/closed semantics. M4c2a implemented: dedicated worker thread, value
message handlers and result publication. M4c2b1 implemented: blocking
`Run` RPC and snapshot canonicalizer, covered by tests. Production still uses
the M4b owner-thread path. M4c2b2 was attempted and reverted: moving
ProcessEuroc to the dedicated worker raised all-path stale to about 24% and
final ATE to 2.67–2.87 cm. The commit/cycle ordering and old-snapshot
compatibility need a new serial-entry design before retrying.

## Acceptance

- No frontend call reaches `Read`/`WriteView`/`ApplyBundleFeedback`.
- Queue-full returns retry, never drops an admitted keyframe or ordinary frame.
- Cancel/drain/shutdown tests pass; no use-after-free or cross-thread view.
- MH_01/raw full sequences complete with no precision regression versus the
  M4b control (MH no-global control 2.085 cm, model 2.046 cm, all 2.133 cm).
- Format, format-check, build and related tests pass.
