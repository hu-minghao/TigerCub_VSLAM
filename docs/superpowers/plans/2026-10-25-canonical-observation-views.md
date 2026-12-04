# Canonical Observation Views Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: superpowers:subagent-driven-development. One bounded task with fresh Luna implementer and independent Sol spec/quality review. Do not start C++ until main releases the ongoing134-test regression/source freeze.

**Goal:** Provide actual operation-local canonical observation ranges and indexed memberships after an accepted fusion, preserving the historical first-occurrence barrier without frontend whole-archive traversal.

**Architecture:** Compose the accepted raw observation view with an immutable alias revision and observation-record sequence cutoff. A captured range pins its raw record and aliases and selects first-occurrence ordinals only for records at/before the accepted barrier. A typed accepted-fusion factory privately pins the result's sparse aliases without frontend compaction or a public chunk getter.

**Tech Stack:** Existing C++17/Eigen/OpenCV/Ceres environment, standard containers and shared immutable ownership. No dependencies/settings/estimator changes.

**Spec:** ../specs/2026-10-24-versioned-local-global-map-design.md and 2026-10-24-versioned-map-integration-draft.md, particularly zero-new-merge barrier, record-seq cutoff, complete ACK and sparse aliases rulings. This narrows the already approved map architecture; it does not introduce a new behavior choice or approval request.

**Models:** Main GPT-6.1 Sol designs/reviews; fresh implementer GPT-6 Luna codes/builds/tests. Planning-with-Files maintained manually in experiments/frontend-backend-separation-261024.

## Global Constraints

- Candidate /tmp/vslam_separation_261024a, ROOT algorithm untouched. Parent402 source map b1e/indexed-fusion/fix2/source-manifest-402.json SHA d8ff0deaed6ca9e21972d641edaa675c5a18bc4bb8c0bc6874a8a5b7a7bbf6f1, files are plain SHA strings. Both B1e tasks accepted, final combined static review accepted. Full134 regression still running at plan writing; do not edit/build/test against it.
- C++17/Google/.clang-format; every cpp<=500 lines. Required format -> format-check -> build -> exact enumeration -> actual tests. Absolute build cwd via cmake -E chdir. Capture actual RED/failures/return codes immediately. No Git mutations, native experiments, pipeline/CLI/evaluator/data changes.
- Existing raw ranges preserve multiplicity. Barrier cutoff is selected effective observation RECORD last_seq, not frame ID, alias epoch or a permanent dedup switch. Always canonicalize returned IDs against the pinned aliases; deduplicate only last_seq<=barrier. Post-barrier records retain ordered multiplicity.
- Public outputs are values or typed owning ranges; no mutable record/alias chunk getter. Raw view/lookup borrows its overlay on the same owner thread and detects generation changes; overlay must outlive view queries. Captured ranges own their selected record and aliases and survive overlay/view/result destruction. This is lifetime safety, not a backend final-deletion guarantee.
- No publication, target replacement, ACK acceptance, XYZ, geometry/basis/host update or retirement queue in this task. Complete coherent prior ACK state and caller acceptance remain transaction preconditions. Factory binding an accepted result does not itself accept or publish it.

## Design choice

Whole-archive eager canonicalization on frontend is rejected by the approved performance design. Permanently deduplicating every future record would change factor multiplicity. Select the requested frame's ordinals lazily, gated by its record sequence; indexed observer sets still union complete raw members and ignore factor multiplicity. No max-ID allocation or archive enumeration.

## Review Focus

- Historical frame5 replacement at seq n+1 retains duplicates even while another larger frame ID at seq<=n is deduplicated.
- Sparse accepted alias state must be usable without MaterializeIndexedFusionAliases on frontend; rank root differs from public min and complete base raw members still produce correct observers.
- Stale raw operation/callbacks reject after any overlay mutation; a previously captured range remains usable and pins the exact old record.
- Raw-to-fusion binding MUST return raw postings, not already canonical-class postings (the planner enumerates raw members itself).
- Accepted-result destruction cannot invalidate a range; no retention of borrowed callback state or exposed archive containers is introduced.

## Task 1 — canonical views and actual fusion binding

**Files (nine total, three new ->405 sources):**
- Create src/extras/vslam_keyframe_localization/canonical_observations.h
- Create src/extras/vslam_keyframe_localization/canonical_observations.cpp
- Create tests/keyframe_canonical_observations_test.cpp
- Modify src/extras/vslam_keyframe_localization/observation_store.h and observation_read_view.cpp ONLY to add the session query below.
- Modify src/extras/vslam_keyframe_localization/indexed_fusion.h ONLY forward declaration/friend class below. No changes to its implementation or prior tests.
- Modify registration only CMakeLists.txt, cmake/Extras.cmake, tests/CMakeLists.txt.

**Interfaces (namespace keyframe):**

1. Add `uint64_t ObservationReadView::session() const;` Calls existing CheckGeneration then returns pinned root session. Not noexcept because stale queries must throw logic_error. No scan.

2. `class CanonicalObservationRange` has private constructor friend CanonicalObservationReadView. Public `ObservationFrameInfo info() const noexcept; size_t size() const noexcept; Observation at(size_t ordinal) const;`. Ordinary value copy/move is allowed, like ObservationRange: all underlying data are immutable. Private fields pin ObservationRange and shared<const AliasRevision> and selected raw ordinals. No public root/chunk getter. at out_of_range. Construct by walking ONLY raw.size() observations in order, keeping all ordinals for record.last_seq>barrier; otherwise first occurrence of aliases.Canonical(raw.point). at returns original payload with point replaced by pinned canonical ID. Copy preserves independent ordinal vectors and immutable record ownership.

3. `class CanonicalObservationReadView`:
- Constructor `(ObservationReadView raw, std::shared_ptr<const AliasRevision> aliases, uint64_t barrier_seq)`; null aliases reject invalid_argument; query raw.session (stale reject) and require same nonzero session. Sparse aliases allowed. barrier0 allowed startup; no hidden complete-source coherence scan.
- static `CanonicalObservationReadView ForAcceptedFusion(ObservationReadView raw, const IndexedFusionResult& accepted);` Use accepted private aliases and commit_seq, not backend MaterializeIndexedFusionAliases. Caller must already have accepted the result and applied complete target replacement/ACK to coherent raw source; no side effect. Add forward declaration + `friend class CanonicalObservationReadView;` to IndexedFusionResult; implementation can include its private internal header. Do not expose its private alias handle publicly.
- `MapCoordinateEpoch epoch() const noexcept; uint64_t barrier_seq() const noexcept;`
- `CanonicalObservationRange Observations(int frame_id) const;` obtains existing raw.RawObservations(frame_id) (generation/effective-version checks), then constructs owning range. info is ORIGINAL effective source provenance, not restamped metadata.
- `std::vector<int> Observers(int point_id) const;` complete aliases.Members(point_id), union raw.RawObservers(member) sorted unique; affected entries only. Unknown nonnegative IDs implicit singleton; negatives invalid_argument. No unrelated frame scan, no max-ID vector.
- `std::optional<int> FirstKeyframeObserver(int point_id) const;` iterate sorted Observers and raw.RawObservations(frame).info.keyframe; earliest ordered KF. No separate permanent archive cache.

4. `FusionObservationLookup MakeIndexedFusionObservationLookup(ObservationReadView raw);` Query raw.session at construction to reject stale operation. Returned two value callbacks capture copies of the same raw operation (same immutable root/borrowed overlay/generation). raw_observers(point) calls raw.RawObservers(point), frame_info(frame) calls raw.RawObservations(frame).info. Never canonicalize/dedup postings here. Overlay must outlive callback calls; these are operation-local callbacks, and the planner retains none.

**Mechanism:** Raw view copy only copies root handle/overlay pointer/generation, never raw archive maps. Range materialization uses ordinal vector plus a set for first occurrence in one requested frame; observer class union uses sorted vectors for complete raw members. Alias sparse revision pins a materialized base as accepted in B1e; no chain/compaction introduced. Existing raw overlay precedence and role validation stay unchanged. No source changes while full134 regression active.

- [ ] Step1: after main release, validate all402 parent hashes and preserve all6 existing modified-file bytes. Read related headers/cpp/tests/CMake. Write/register test; format/check and capture actual missing-header/API RED before production.
- [ ] Step2: implement the exact interfaces and registrations. Source header includes aliases/observation_store/indexed_fusion; friend only is the narrow typed access to private result aliases. The accepted factory copies immutable handle by value and performs normal constructor session checks.
- [ ] Step3: actual barrier fixture. Build immutable raw snapshot with historicalframe5 repeated9 distinct payload atseq<=n, ordinary/suffix larger IDs and differentseq, then an overlay replacement of frame5 atn+1 with repeated9; compare canonical range payload/order against unchanged StereoMapFusion::Canonicalize for <=n and raw multiplicity for >n. In BOTH barrier proposals use a DISTINCT planner target (e.g. frame20), never repeated historical frame5: explicit target replacement must not mask a broken range barrier. Preserve/check frame5 raw duplicate storage unchanged by factory/range reads. Empty accepted fusion atn must gate dedup even zero unions. Feed ForAcceptedFusion actual planner output; after subsequent accepted barrier n+1 (using backend compacted alias base for that NEXT proposal), frame5 dedups to its first payload. Do not use a test-only materializer to stand in for the new production range.
- [ ] Step4: actual fusion binding fixture. Coherent raw snapshot/overlay + nontrivial alias base whose union rank root differs from min. Use MakeIndexedFusionObservationLookup with real PrepareIndexedFusion; explicitly stage accepted target replacement with commitseq n and increased revision before ForAcceptedFusion. Compare final canonical class observers/first KF and target/historical observations with pre/post-canonicalized unchanged StereoMapFusion oracle. Include ordinary/unarchived suffix conflict and prior add-only ACK, alias-complete raw members, unrelated duplicates, skipped pair then later successful original ID. Query only selected frames/members; no wholepoint_count data. Preserve all old B1e tests unchanged.
- [ ] Step5: lifetime/admission fixtures. Create range via accepted factory, destroy result/view/overlay/external snapshot then read range complete payload/info/at bounds. Retain old range across overlay PutFrame and verify unchanged while old view queries/session and bound callbacks throw logic_error. Fresh views see replacements incl raw posting removal. Constructor wrong session/null aliases rejects with correct exception; unknown and negative point/frame queries; root-only and overlay-losing-to-newer-root cases retain existing B1c semantics. Include session query generation guard and sparse accepted-alias factory without compaction; factory never mutates source.
- [ ] Step6: format -> format-check -> full build -> enumerate/actual THIRTEEN CTests with anchored set prior12 plus extra_canonical_observations. Target extra_canonical_observations_test linked keyframe_stereo. Exact regex: `^(extra_temporal_cycle|extra_aliases|extra_indexed_fusion|extra_indexed_fusion_validation|extra_observation_store|extra_map_coordinates|extra_geometry_cache|extra_geometry_cache_validation|extra_geometry_tracking|extra_tail_anchor_index|extra_async_loop_correction|extra_stereo_geometry|extra_canonical_observations)$`. Build the corresponding `_test` targets or all targets. No --test-dir. Verify exact names, not return0 alone. No full MH01 benchmark in this dormant component step.
- [ ] Step7: freeze evidence under experiments/frontend-backend-separation-261024/b1f/canonical-observations/: correct9-file immediate-parent diff/tar,405 manifest computed from ALL current files with accepted402 preimages, logs/rc/linecounts/report. Tar once, then hash/report, independently compare all405 live/source members/9file scope. Never overwrite earlier bad or accepted artifacts. Independent review before follow-on store/coordinator work. Unit acceptance does not prove realtime/accuracy or complete B integration.

## Self-review

This implements the already specified canonical range/barrier layer and actual raw-store-to-planner binding, rather than another test-only barrier model. It deliberately does not implement geometry snapshots, atomic commit, coordinator or backend retirement. Every new API has a producing file and concrete test; private result access is a class friend, not a public chunk handle. Nine-file scope arithmetic:402+3=405. Current134 full regression/source freeze is a release gate, not something the new implementer may bypass.


## Main review ruling: test split for the required three fixture repairs

Initial405 implementation is production-clean by static review but needs three planned test discriminators (see b1f/canonical-observations/review.md). Main GPT-6.1 Sol authorizes repair1 ownership ONLY tests/keyframe_canonical_observations_test.cpp, NEW tests/keyframe_canonical_fusion_test.cpp, and registration-only CMakeLists.txt/tests/CMakeLists.txt. Move no production code and delete no existing guards. The new test translation unit joins the SAME extra_canonical_observations_test executable via target_sources, with a named external test runner called by existing main; no second main/new CTest. Register new file for formatting. This keeps each cpp<=500 without compressing tests or silently dropping earlier fixtures. Result406 sources; wholeB1f scope10files, four new relativeaccepted402. Repairdiff against frozen405 has four files (one new/three changed); refreshtaskarchive10files. Required CTest set stays exact13. Evidence lineage includes frozen405 SHA3201766d38000f6161ad8ebebb72ddd7ba46cc28efcae55c3d171497d7b35724 and accepted402, all current406bytes hashed. Cost: one additional test translation unit and two registration additions; no runtime algorithm change.
