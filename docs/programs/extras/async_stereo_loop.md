# Asynchronous stereo loop closure

Live stereo mapping requires asynchronous loop detection and pose-graph optimization in both GUI and headless mode.

```bash
./build/extras/vslam_keyframe_localization \
  --euroc-dir /path/to/MH_01_easy/mav0 \
  --output results/mh01_async \
  --loop-vocabulary /path/to/orb_vocab.fbow --profile-frontend \
  --frontend-threads 4 --backend-threads 2 --loop-features 2000 \
  --async-correction-fast-path --async-correction-targeted-observers
```

The runner selects the vocabulary from `--loop-vocabulary FILE`, then
`VSLAM_LOOP_VOCABULARY`, then the workstation default path. Live mapping checks
for FBoW 0.0.1 support and a valid vocabulary before it starts. Archive replay
and localization against an existing long-term map use their own input
pipelines.

The asynchronous backend commits the graph correction before preparing a
separate cross-region fusion update. Keyframes, their anchored ordinary frames
and landmark positions follow the optimized graph. The asynchronous event CSV
records the independent fusion outcome in `fusion_status`.
Use `--image-mode raw` for an original fisheye dataset. Loop verification and
fusion use both calibrated cameras and the measured right-image row.
Live mapping schedules enabled sparse local BA in the background. The map
owner rejects BA results computed before a geometry correction. At EOF it
drains loop proposals first and then finishes local BA, which builds any
pending window from the current map. The `legacy`, `temporal` and
`covisibility` neighborhoods all work with asynchronous loop closure. To
enable reclamation, use
`--reclaim-retired-payloads --keyframe-lifecycle-apply-tracking
--keyframe-lifecycle-apply-local-ba --ba-neighborhood temporal`.
The map owner reads archived endpoint observations as fusion evidence and
checks historical common observers before merging point IDs.

Before graph optimization, the backend cross-checks the verified transform
against a nearby committed loop or another geometrically verified pair. It
uses local endpoint motions from the live pose snapshot to compare the two
constraints. `loop_consistency.csv` records the supporting pair, the comparison
result and the SE(3) residual. Candidates with unavailable independent evidence
continue through the ordinary geometry and graph checks.

`--async-loop-keyframe-stride N` selects every Nth keyframe for image
detection and place indexing. Every keyframe still contributes its node and
relative odometry edge in FIFO order. Frontend priority uses a stride of 2 and
a queue age budget of 300 ms for both cameras. Explicit settings override
these defaults. Coarser sampling reduces the work needed to drain the queue and may miss short
revisits. The run manifest records the stride. The background CSV records
whether each task ran detection and separates feature extraction, vocabulary
conversion and index timing.
The fast correction path and targeted observation table are on by default; use
`--no-async-correction-fast-path` or `--no-async-correction-targeted-observers`
for the legacy control. `--frontend-threads` controls frontend stereo/anchor
parallelism and `--backend-threads` controls background query/geometry
parallelism. On the current MH_01 machine, backend threads 2 reduces loop
feedback and EOF drain substantially but competes with the frontend; backend
threads 1 preserves lower frontend latency.
`--baseline` resets frontend priority, profiling and loop tuning. Live
mapping still starts the asynchronous backend and uses the same vocabulary
selection rules.

Every frontend keyframe enters a FIFO queue. The worker retains at most eight
queued stereo image pairs and rereads uncached images from its own dataset
reader; keyframe metadata is never dropped. The before/after trajectory
evidence is captured as compact pose rows during a correction and written after
the drain, so the filesystem writes do not occupy the frontend prepare window.
The frontend continues tracking while detection and graph optimization run.
The local mapping owner prepares each correction against the live map. Frame
boundaries and end-of-input draining use the same commit path. The owner
validates the candidate and publishes the observation index and map version
before acknowledging the proposal. The loop worker then commits the
corresponding graph.

At end of input the runner first saves `frontend_finished.csv` and
`frontend_finished.tum` from the last frontend state. It then closes the queue
and continues pumping proposals until all queued keyframes have completed.
The post-drain online map and `progress.csv`/`progress.tum` include any
corrections accepted during draining; they do not represent the earlier
frontend-finished snapshot. Standard visual mapping then queries all readable
keyframes with the vocabulary and checks previously missed candidates with
model-specific stereo geometry and independent nearby evidence. A new verified
loop batch initializes a global SE(3) graph solve, followed by joint sparse
Schur optimization of keyframe poses and supported 3D landmarks. The drained
map remains the export when no novel loop survives or the candidate fails
validation. The scan and solve are reported in `final_loop_refinement.json`.
With `--record-optimization-stages`, the graph-only candidate and any
committed joint result are saved for comparison. Explicit photometric and
inertial experiments keep their own finalization.
Cancellation stops queued work and joins the worker before session state is
destroyed.

`frontend_profile.csv` records per-frame frontend total time, enqueue time,
correction preparation and publication time, queue depth, processed work,
accepted proposals, applied corrections, and graph epoch. The total includes
image reading, local optimization, queue insertion, correction preparation
and publication, frame hooks, and periodic progress output; writing the profile
row itself is excluded. `async_loop_profile.csv` reports background work, while
`async_summary.json` separates queued, processed, cancelled, accepted, and
applied work and reports peak queue/cache sizes, drain time, frontend
completion time, and system completion time. These timings are separate;
asynchronous mode does not by itself claim real-time operation.

`frontend_waits.csv` splits frontend waits into map-boundary, snapshot, commit,
and history-read times. `global_loop_events.csv` records the first online frame
that can use each correction in `online_effect_frame` (empty for corrections
applied during EOF drain). It also records wall-clock time from enqueue and
proposal to map publication, and from enqueue through any subsequent fusion.
`frontend_total_ms` includes the wait for a snapshot submitted by the previous
frame. Deliberate playback pacing and GUI pause are excluded.

The following budgets are in milliseconds. The queue age budget defaults to
300 with frontend priority. Without frontend priority the default stride is
1 and the default queue age budget is zero. The pose graph time budget also
defaults to zero. A budget of zero removes that time limit.

- `--async-loop-max-queue-wait-ms` skips stale image detection when a later
  detection opportunity is already queued. The skipped task still contributes
  its graph node and odometry edge. See `detection_budget_skip` in
  `async_loop_profile.csv`.
- `--async-pgo-time-ms` budgets each asynchronous pose-graph build and solve.
  A usable solution must pass the ordinary acceptance checks. See
  `budget_exhausted` in `pose_graph.csv`.

Solver budgets are soft. A solver iteration can finish after the deadline, and
publishing a usable result can take additional time.

### Frontend priority

Frontend priority is the default for live mapping with sparse local BA. The
default feature target is 250 for rectified stereo or 160 for raw fisheye.
The backend publishes graph geometry at a normal frame boundary and applies
landmark fusion in proposal order after input and graph work have drained.
Pending local BA uses the corrected map before final export.

`global_loop_events.csv` marks a graph commit with `fusion_status=deferred` and
records the outcome in a corresponding `fusion-drained` row. Geometry publish
time and the first affected online frame are on the graph row. The time through
fusion is on the drain row.
Use `--no-realtime-priority` for inline fusion. Sparse local BA remains
deferred in live mapping. Explicitly selected dense BA and map replay
use their own scheduling.
