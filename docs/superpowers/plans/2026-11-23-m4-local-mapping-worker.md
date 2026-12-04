# M4 independent local mapping worker

## Goal

Move local mapping ownership and execution into one `LocalMappingWorker` that
serializes mapping phases, owns the formal map, and lets the frontend exchange
value messages and immutable snapshots instead of cross-thread views.

## Invariants

- Exactly one owner thread drives backend writes and local BA application.
- Ceres worker threads are solvers only; they never own or publish map state.
- The frontend never calls `Read`/`WriteView` off the owner thread.
- A finished BA result is applied before any maintenance commit changes
  `geometry_generation` (already enforced by commit `56c0873`).
- Admitted keyframes are never lost. Optional maintenance batches may be
  skipped under a bounded budget and must be reported as skipped.
- A full queue returns an explicit accept/retry/reject result; it never
  pretends a delayed result is the latest.
- Existing ordinary pose/from_anchor and online/global output semantics stay
  unchanged unless a separate single-factor experiment changes them.

## Slices

### M4a: worker ownership facade (this slice)

- Add `LocalMappingWorker` owning `LocalMappingBackend`, optional `BundleWorker`
  and optional `LocalBaScheduler`.
- Expose owner-thread accessors; reject access from any other thread.
- Wire `ProcessEuroc` through the worker. No thread change and no behavior
  change; existing full regressions remain the acceptance.
- Test construction, optional BA/scheduler ownership and off-thread rejection.

### M4b: serial mapping cycle

- Move drain-feedback, M3 maintenance, legacy map updates, BA submit and alias
  synchronization into one `LocalMappingWorker::RunCommittedFrame` entry.
- The entry is owner-thread serial and still called by the frontend.
- Add a test that a finished BA result is always applied before maintenance.

### M4c: bounded value messages and dedicated thread

- Define keyframe-proposal, ordinary-commit, maintenance-request and
  cancel/drain messages.
- Run the worker on its own thread; frontend submits value messages and consumes
  published immutable snapshots, admission states and feedback events.
- Bound the queue; define accepted/retry/rejected outcomes and skip optional
  maintenance under load.
- Preserve ordinary frame timing and initial trackable point publication.
- Define snapshot publication, cancellation, drain and shutdown ordering.

### M4d: single scheduler

- Remove the production `BundleWorker` second-scheduler path from the frontend;
  the worker alone requests/solves/applies local BA.
- Keep global BA as an offline finish stage.

## Detailed design required before M4c

- Message payloads and ownership (no borrowed map views).
- Snapshot revision/geometry generation and publication protocol.
- Keyframe admission based on an older snapshot.
- Ordinary frame ordering and from_anchor propagation.
- Global loop/pose-graph correction applied serially on the worker.
- Cancel, drain, queue-full and shutdown behavior.
- GUI/CLI shared path and synchronous test drive hooks.

## Acceptance

- M4a: format, build, existing regressions; off-thread access rejected.
- M4b: ordering invariant test and full M3/MH/raw functional regression.
- M4c: queue bounds, skip/retry, cancel/drain, snapshot immutability, no lost
  admitted keyframes; MH online/final ATE must not regress versus the current
  control.
- M4d: one scheduler only; no production path submits BA from the frontend.

## Status (2026-11-23)

M4a implemented and wired:

- `LocalMappingWorker` owns `LocalMappingBackend`, the optional background
  `BundleWorker`, and the optional `LocalBaScheduler`.
- Accessors enforce the owner thread; off-thread access throws.
- `ProcessEuroc` now constructs the worker and passes its owned components to
  the existing update/finish paths. No thread or behavior change.
- New test `extra_local_mapping_worker` covers ownership, optional components
  and off-thread rejection.
- format, format-check, full build and 9 related tests pass.
- 240-frame smoke: control final ATE 0.4823 cm, model 0.4911 cm (same level as
  the pre-refactor prefix).

M4b is implemented: `LocalMappingWorker::RunCommittedFrame` owns the serial
committed-frame cycle and the body moved out of `euroc_pipeline_updates.cpp`.
Only map ownership is enforced; BundleWorker/LocalBaScheduler unification is
M4d. M4c–M4d are not implemented. The next slice is the bounded value-message
queue and dedicated worker thread; the detailed protocol listed above still
requires confirmation.
