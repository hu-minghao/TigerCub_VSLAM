# Local Mapping M2-b implementation plan

> Use test-driven-development and verify the owner and dataset entry points.

**Goal** — Activate conservative map point lifecycle maintenance using the M1 observation index.

**Architecture** — The owner derives candidate and confirmed state from distinct committed keyframes. The manager stores terminal retirement per stable slot. After BA or legacy observation reconciliation removes the last raw observer of a session-born point, record retirement. Alias-producing modes are excluded until the owner has authoritative canonical membership. Weak geometry and single-KF support are insufficient grounds for retirement. Archive format is unchanged.

**Tech stack** — C++17, existing observation index and stereo pipeline tests.

- [x] Extend the owner observation test for state transitions, ordinary support, stable IDs, stale proposals, and snapshot filtering in both camera modes. Check that a new owner token advances its geometry generation and that old snapshots remain immutable.
- [x] Add manager slot state, retire from the existing observation replacement boundary, reject retired observation IDs, and filter explicit snapshot point requests. Existing BA consumes the committed observation vectors. At descriptor publication, use the current frame graph to remove cached descriptors with no observers and retain the original point slots.
- [x] Run format, format-check, build, relevant tests and dataset checks. Record verified results and remaining policy work.

The first enabled rule only responds to actual observer loss, without selecting a candidate age or uncertainty cutoff. Candidate expiry and canonical-group retirement require separate evidence. The existing runtime and 3 cm acceptance targets remain in force.

The retirement comparison uses only frames that actually replace indexed observations. It compares the number of lost frame links with existing reverse postings and also checks for replacement frames that retain or add the point. All lookup and allocation happen before index commit. Archived point provenance and retirement are session-local. Import keeps the slot but does not reconstruct retired state from absence of observations.

Build and focused checks completed. The owner test first failed to compile against the old API as expected; both camera cases passed with the implementation. Three direct test invocations needed an output root, and passed after rerunning with the arguments from tests/CMakeLists.txt. No source patch was needed for this invocation error.

The completed focused suite covers observation reconciliation, owner lifecycle, landmark origins, diagnostic pipeline and report, landmark quality, owner snapshots, local snapshots, snapshot tracking, descriptor export, async loop integration, and the raw frontend. The additional transfer fixture checks that moving the last observation into another frame in the same write leaves the point live.

The full MH_01 run used the previous production CLI arguments, including temporal local BA and two global passes of at most 30 iterations each. All 3682 frames were valid, with 3638 ground-truth matches. Metric SE(3) ATE RMSE was 2.01630 cm online, 2.87310 cm after global BA, and 2.92620 cm after ordinary frame refinement. Historical production runs under these options reported 2.5863–3.2564 cm final ATE. This single run met the 3 cm threshold and is insufficient to attribute accuracy changes to retirement. The online and final archives both have 70,317 stable point slots. The archives have zero and 19 slots without observers respectively. The latter count describes map support, since the unchanged archive format does not serialize the retirement bit.

The raw-fisheye GUI completed all 1927 frames and passed the control, pixel and map-export checks. Independent evaluation confirmed trajectory integrity. That sequence lacks ground truth for ATE. Both datasets completed once without interruption, so the five-run joint stability requirement is still open. Exact artifacts are in `results/local-mapping-m2b-261122.V5PwVE/`.
