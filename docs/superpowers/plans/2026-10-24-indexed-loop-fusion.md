# Sparse aliases and indexed loop fusion implementation plan

> For agentic workers: REQUIRED SUB-SKILL superpowers:subagent-driven-development. Two sequential tasks, fresh implementer and review per task; no parallel C++ workers.

Goal: Execute actual ordered fusion decisions from indexed memberships, preserving legacy behavior without frontend full-parent/observer construction.

Architecture: Backend materialized aliases store compressed sparse classes. A proposal builder uses union by rank, separate public minimum IDs, and spliced constituent-base-class lists. The actual fusion planner stages the historical target payload and affected classes through value callbacks from a pinned observation operation, preserving complete ordered decisions. Unchanged StereoMapFusion is the independent oracle.

Tech stack: C++17 map node handles/list splice/private immutable Pimpl, existing Observation/ObservationFrameInfo/MapFusionResult. No dependency change.

Spec: ../specs/2026-10-24-versioned-local-global-map-design.md; dependent integration draft; ../../../experiments/frontend-backend-separation-261024/alias-indexed-fusion-seam-design.md and alias-indexed-fusion-seam-review.md.

Models: main GPT-6.1 Sol plans/critically reviews; implementer GPT-6 Luna codes/builds/tests; independent preferred GPT-6.1 Sol reviewer. Full engineering execution already approved; this is a bounded continuation.

## Global constraints

- Candidate /tmp/vslam_separation_261024a. Accepted B1d391 checkpoint b1d/fix2/fix2-source-manifest.json SHA3f7c17e01a8f69f4e1adef7ad9ba1d289181fc26196a1d6eb4029c989b118004. Entries current_sha256. ROOT algorithm unchanged; no git/native/dataset/evaluator/settings/CLI/pipeline edits.
- C++17/Google/.clang-format; every feature/test cpp<=500. Register source/header/test formatting and Extras/tests. Required format→format-check→build→enumerate→actual CTests from absolute build cwd. Preserve failures and correct immediate-parent preimage diffs.
- Existing StereoMapFusion::Apply/Canonicalize/Synchronize unchanged as oracle. Public representative ALWAYS minimum raw stable ID, independent of rank root. No max-ID allocation, full frontend parent clone, full-frame observer scan, or repeated full member-class copy on union.
- Coherent inputs include FULL prior ACK adds/replacements/unions/barrier through prior n, not merely compressed aliases. New proposal base must be materialized, never the preceding sparse layer. No changing a base pointer under an existing DSU.
- Current means legacy fusion TARGET proposal.geometry.current, possibly historical. Replace only its memberships, preserving latest frontend/ordinary/unarchived suffix conflict observations. Barrier cutoff is observation record seq, not frame ID or every future replacement.
- No XYZ/PGO/live publication here. Later map transaction resolves old-host geometry before accepted alias/rehost, stamps observations, and handles journal/retirement. Unit acceptance does not establish complete B integration, strict original6+online2 or real-time mean/p95<=50ms.

## Review focus

- Nontrivial base classes, rankroot!=minimum and sparse huge IDs must retain complete unique raw members.
- A skipped earlier pair never changes later original match IDs; actual accepted unions alone change subsequent present/closest.
- Observer sets include ordinary/suffix and staged target additions/replacements; cached target membership cannot go stale.
- Zero-union accepted correction still needs a global first-occurrence barrier; later record seq>barrier retains its own payload until a later barrier.
- Failed staging/Freeze leaves external root/payload valid; all allocation precedes consuming builder state or publishing ownership.

## Task 1 — Immutable alias revisions and sparse proposal builder

Files: create src/extras/vslam_keyframe_localization/aliases.h, private aliases_internal.h, aliases.cpp, alias_sparse.cpp, tests/keyframe_aliases_test.cpp. Modify registration only CMakeLists.txt, cmake/Extras.cmake, tests/CMakeLists.txt. Eight files, five new→396-source checkpoint.

Public API, namespace keyframe:

- struct AliasUnion { int keep=-1; int retire=-1; };
- AliasRevision: private constructor/Pimpl, public destructor; delete copy/move construction/assignment. Methods MapCoordinateEpoch epoch() const noexcept; bool materialized() const noexcept; int known_max_id() const noexcept; int Canonical(int point) const; std::vector<int> Members(int point) const. Unknown nonnegative ID is singleton identity; negative rejects invalid_argument. Members returns sorted unique COMPLETE raw IDs by value. No raw containers/chunk pointers escape.
- std::shared_ptr<const AliasRevision> MakeIdentityAliases(MapCoordinateEpoch epoch): materialized identity root; session nonzero, any uint64 epoch, including max (which a builder cannot advance).
- std::shared_ptr<const AliasRevision> MaterializeAliases(std::shared_ptr<const AliasRevision> revision): BACKEND-only compaction. Null rejects; already materialized may return same handle. Sparse becomes compressed equivalent root in SAME epoch. Traverse retained aliased/touched IDs, never every ID up to max.
- AliasBuilder: explicit AliasBuilder(std::shared_ptr<const AliasRevision> base); destructor; noncopy/nonmove. Base materialized/non-null, epoch<max. Methods int Canonical(int) const; std::vector<int> Members(int) const; std::optional<AliasUnion> Unite(int first,int second); std::shared_ptr<const AliasRevision> Freeze(). Unite accepts RAW IDs, resolves actual classes, returns their preunion public keep=min/retire=max, or nullopt if same class. No-op installs no unnecessary nodes. Freeze derives target epoch=base+1 and seals builder; all subsequent queries/Unite/Freeze throw logic_error.

Mechanism: materialized nonidentity raw→min map and nontrivial min→sorted full member vectors. Sparse node keyed by base.Canonical(raw); parent/rank/public minimum plus std::list of constituent BASE class IDs. Union by rank; ties choose smaller internal root key. Allocate absent nodes/list elements before nonthrowing same-allocator node insertion/parent/min/rank/list splice. Canonical follows parent and returns separate minimum without member enumeration. Members expands only the selected component's constituent base member lists/singletons and sorts. known_max_id tracks all retained alias members; an unknown no-op does not register that identity.

Freeze allocates root/Pimpl/shared control block BEFORE moving/swapping sparse maps; failure leaves builder open and unchanged. No full clone for exception safety. Materialization groups retained base IDs plus touched sparse keys by final Canonical. It creates no physical epoch/union. No bare shared substorage escapes.

- [ ] Step1 RED: verify391 preimages; read old fusion/types/CMake; register core fixtures, format/check, capture actual missingheader/API RED before production.
- [ ] Step2 implement: unions (10,20),(30,40),(10,30),(1,10)→members{1,10,20,30,40}/Canonical1 despite rankroot. Independent TEST connected-component/BFS integer oracle for deterministic pairs; complete Members/minima. LargeID2000000000 no huge allocation. Negative/noop/unknown identities; originalbase immutable.
- [ ] Step3 freeze/materialize: sparse base rejected, equivalent materialized base accepted. Two proposals fold once. Empty Freeze advances target epoch; compaction does not. Old revisions survive newbuilder. Null/session/maxepoch/closedbuilder errors. Descending10000 unions + member query; static inspection verifies rank/listsplice, no flaky runtime threshold. Compile-time immutable special-member traits.
- [ ] Step4 validate/freeze: add extra_aliases_test/CTest extra_aliases linked keyframe_stereo; format/check/build prior9+alias; enumerate/run TEN exact tests regex ^(extra_aliases|extra_geometry_cache|extra_geometry_cache_validation|extra_geometry_tracking|extra_observation_store|extra_map_coordinates|extra_tail_anchor_index|extra_async_loop_correction|extra_stereo_geometry|extra_temporal_cycle)$. Eight-file diff/tar,396 manifest with391 preimages, logs/rc/linecounts/report. Independent review before Task2.

## Task 2 — Actual indexed fusion and legacy oracle

Files: create src/extras/vslam_keyframe_localization/indexed_fusion.h, private indexed_fusion_internal.h, indexed_fusion.cpp, indexed_fusion_observers.cpp, tests/keyframe_indexed_fusion_test.cpp, tests/keyframe_indexed_fusion_validation_test.cpp; modify three registration files only. Nine files, six new→402-source total. Task1 implementations unchanged absent main ruling.

Public API, indexed_fusion.h, namespace keyframe:

- struct FusionObservationLookup { std::function<std::vector<int>(int)> raw_observers; std::function<ObservationFrameInfo(int)> frame_info; }; Operation-local VALUE callbacks from one pinned B1c read operation; not retained after Prepare.
- enum class IndexedFusionDecisionKind { kInvalid,kPresent,kPixelConflict,kObserverConflict,kAdded,kMerged };
- struct IndexedFusionDecision { size_t input_ordinal=0; IndexedFusionDecisionKind kind=IndexedFusionDecisionKind::kInvalid; Observation original_match; Observation effective_match; int keep=-1; int retire=-1; int target_ordinal=-1; }; Original payload/ID unchanged. Effective is rooted match at decision, point=actual keep on merge. Nonmerge keep/retire=-1; skip ordinal=-1. Add/replace ordinal is staged target slot at decision BEFORE final dedup.
- struct IndexedFusionClass { int representative=-1; std::vector<int> observer_frames; std::optional<int> first_keyframe; }; Final affected classes only, sorted representatives, unique frame sets through n.
- IndexedFusionResult: private ctor/Pimpl, destructor, deletecopy/move; const value methods MapCoordinateEpoch base_epoch() const noexcept; MapCoordinateEpoch target_epoch() const noexcept; uint64_t commit_seq() const noexcept; ObservationFrameInfo target_info() const noexcept; MapFusionResult counters() const noexcept; size_t target_size() const noexcept; Observation TargetAt(size_t) const; size_t decision_count() const noexcept; IndexedFusionDecision DecisionAt(size_t) const; std::vector<AliasUnion> AcceptedUnions() const; size_t affected_class_count() const noexcept; IndexedFusionClass AffectedClassAt(size_t) const; int Canonical(int) const; std::vector<int> Members(int) const. Invalid ordinal throws out_of_range. Private frozen alias root; no public shared chunk handle. Target info is ORIGINAL provenance, not a falsely stamped accepted replacement.
- std::unique_ptr<const IndexedFusionResult> PrepareIndexedFusion(std::shared_ptr<const AliasRevision> base,uint64_t commit_seq,ObservationFrameInfo target_info,const std::vector<Observation>& target_observations,size_t point_count,const std::vector<Observation>& original_matches,const FusionObservationLookup& lookup);
- std::shared_ptr<const AliasRevision> MaterializeIndexedFusionAliases(const IndexedFusionResult& result): explicitly BACKEND compaction after actual ACK; doesn't apply XYZ/observation effects.

Admission: materialized base/canadvance; n>0; targetmetadata same session/valid/lastseq<=n; point_count<=INT_MAX+1 and base knownmax<point_count if nonempty; callable callbacks. Target payload finite per B1c and IDs within point_count. frame_info(target) matches supplied provenance. Queried observer vectors sorted unique nonnegative; validate frame_info for EVERY observer ID whose membership affects a decision/output BEFORE using it, caching metadata; requestedID/session/seq/revision valid and lastseq<=n. Do not validate only the first KF inspected after a conflict decision. Target metadata was already validated once. Callback exceptions propagate. Validate queried data only; complete source/root/epoch/ACK coherence is validated map-root CALLER precondition, never a hidden archive scan.

Ordered operation: canonicalize staged target with initialbase and first occurrence (async prepass). For each ORIGINAL match reproduce old Apply validation exactly: ID bounds, finite pixelx/y/right, right>=0; then Root; present skip; closest initialdistance2 and STRICT improvement; distance/right1.5 guards; sorted observer conflict. Do NOT strengthen MATCH validation with weight/right_y rules; copy them unchanged. Invalid/present no counter; pixel/observer conflicts increment conflicts; add append/incrementadded; merge actualUnite/min keep, replace closest match.point=keep/incrementmerged. Skipped proposed unions never affect later original IDs. Finally canonicalize staged target by final classes/first occurrence. Empty matches still stage canonical target/targetepoch+1; caller acceptance separately supplies historical barrier through n.

Observers: union RawObservers(rawmember) for complete current class, excluding ONLY fusion targetID. Cache targeted NON-target sets; merge those sets on actual union under canonical minimum. At query time insert target iff current staged payload contains that canonical class. Additions/replacements therefore cannot leave stale target contributions. Preserve ordinary and unarchived suffix frames. Final affected classes come from successful adds/unions, dedup finalrepresentatives; determine firstKF via validated frame_info. No class scan for skipped-only matches except actual conflict needs. No callback retention in result.

ACK/geometry: final target payload + actual ordered decisions/unions + barrier n are complete observation/alias effects. Later transaction resolves old-host keep XYZ BEFORE accepted host/alias changes, synchronizes geometry closure, stamps target observation replacement at n/new revision, and atomically publishes. Planner itself has no XYZ or live publication. Tests may enumerate history for oracle, production may not.

- [ ] Step1 RED: verify accepted396 preimages; register tests, format/check, capture missingAPI RED before production.
- [ ] Step2 real oracle: unchanged StereoMapFusion pre/post Canonicalize all frames then Apply. Compare counters, ALL canonical IDs/members, finaltarget ALLpayload/order, historical first-occurrence views/observer/KF sets, min-ID geometry after oracle Synchronize (test materializes by representative). Mixed orderedadd/merge/skip/present, closest ties/1.5boundaries/invalidmatches, weights/right_y, nontrivialbaseclasses, rankmin/noop. Planner leaves source vectors/root unchanged.
- [ ] Step3 counterexamples: historicaltarget5 with ordinary/newest-suffix coobserver conflict; stagedtarget replacement/addition updates membership. Skipped earlierpair preserves lateroriginalIDs; acceptedearlierpair changes present. Prior add-only ACK point7 into historicalframe5 alreadyseeing8 must be in coherent later input (alias-only base insufficient). Acceptedzero-union barrier dedups unrelatedpoint9; later fullrecordseqn+1 dup retained until laterbarrier, rejected staging publishesnone. Count callback requested IDs, add many untouchedframes/points to prove no unrelated scan.
- [ ] Step4 invalid/lifetime: null/sparse/maxepochbase; sessions/targetseq/bounds/callables; unsortedduplicate/negative observerIDs; wrongframe identity/provenance/future record (including an observer that would otherwise cause an early conflict); callbackthrows. No external mutation. Large sparseID uses tiny callback map/countmetadata, not huge oracle vector. Immutable result/at bounds; callbacks can die after prepare. No final-delete-thread claim.
- [ ] Step5 validate/freeze: targets extra_indexed_fusion_test and extra_indexed_fusion_validation_test / CTests extra_indexed_fusion and extra_indexed_fusion_validation, linked keyframe_stereo. format/check/build prior10+new2; enumerate/run TWELVE exact CTests (anchored prior10 union these2). Nine-file diff/tar,402 manifest+Task1 preimages, logs/rc/linecounts/report; independent review. No native until full B integration.

## Self-review

This plan produces the actual indexed fusion algorithm, not only integer storage. Alias classes, observer sets and raw factor multiplicity stay separate. Source-host/frozen/basis rules remain geometry/map transaction duties. Immutable result consumes private sparse state and keeps no borrowed observation callbacks. Root retirement still requires backend ownership at later publication. Exact immediate-parent checkpoint/diff must be used even for files absent from older baselines.
