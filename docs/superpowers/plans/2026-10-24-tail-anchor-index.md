# Tail anchor lookup implementation plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development. Execute this bounded task before dispatching the following storage/archive tasks.

**Goal:** Resolve the nearest prepared ancestor of a new tail KF without replaying the full suffix, retaining its cached current-base graph pose and checking epoch coverage.

**Architecture:** An append-only frontend-owned KF ancestry index uses binary lifting over parent IDs. Each node caches its graph pose at birth, computed once in the existing `B_child = inverse(E_parent_child) B_parent` order. A lookup returns the prepared ancestor plus that cached current-base pose, rather than recomputing pose products with a new floating-point association. This is dormant B1b; no estimator or threading integration yet.

**Tech Stack:** C++17, existing CameraPose/GraphCoordinateBasis/MapCoordinateEpoch, standard containers; no dependency changes.

**Spec:** `../specs/2026-10-24-versioned-local-global-map-design.md`, dependent integration draft and `../../../experiments/frontend-backend-separation-261024/versioned-protocol-preflight.md` (ancestor+transform OR stored current-base graph pose, and prior-n epoch coverage).

**Models:** main GPT-6.1 Sol plans/reviews; implementer GPT-6 Luna codes/builds/tests. Existing user authorization remains in force.

## Global constraints

- Start from accepted dormant B1a source manifest374, SHA806ff9f91de0cf81544bda5b988c16808c2ed431c6824ae24d0d276c5405fe07; candidate `/tmp/vslam_separation_261024a`. ROOT source remains protected. No git, native benchmark, failed-index restoration or estimator/CLI changes.
- C++17/.clang-format, each feature cpp<=500; register all new files in CMake source/format lists. Required format→format-check→build→actual tests; CMake3.16 CTest from absolute build cwd.
- Prepared coverage is a **prefix of KF frame IDs**, supplied as `prepared_through_frame_id`; it is NOT frontend transaction seq m. Coordinator later maps m to its last covered KF. All ancestors with ID<=this prefix are covered.
- Uncovered tail nodes must all be born in the proposal base epoch. Next-proposal coverage includes prior commit n. This helper detects a violated birth-epoch condition; it does not enforce coordinator ACK sequencing or rerun PGO.
- Return cached graph basis, never a BA-updated live pose. Retain strict original6+online2 gates for later integration; no speed/precision/complete-separation claim from dormant tests.

## Review focus

- Noncommuting transforms: preserve the existing edge orientation and cached sequential graph pose.
- Branches/sparse IDs: nearest covered ancestor is on the actual parent path, not the greatest globally covered ID.
- Cross-commit uncovered old birth epoch: reject rather than applying only the newest correction to old coordinates.
- Long suffix: bound actual lookup table probes logarithmically, without timing thresholds or hidden linear validation scans.
- Bad append/query inputs: reject without consuming IDs, modifying existing nodes, or changing cached poses.

---

## Task B1b: append-only tail ancestry

**Files:** create `src/extras/vslam_keyframe_localization/tail_anchor_index.h/.cpp` and `tests/keyframe_tail_anchor_index_test.cpp`; modify only registration in `CMakeLists.txt`, `cmake/Extras.cmake`, `tests/CMakeLists.txt`. Existing B1a files remain unchanged. Register test target `extra_tail_anchor_index_test`, CTest `extra_tail_anchor_index`, linked to `keyframe_stereo`.

**Interfaces (namespace keyframe):**

- `struct TailAnchorLookup { int prepared_ancestor_id = -1; GraphCoordinateBasis tail_basis_at_birth; size_t jump_table_probes = 0; };`
- `class TailAnchorIndex` with default empty state, `void AddRoot(const GraphCoordinateBasis& root);`, `GraphCoordinateBasis Append(int frame_id, const GraphCoordinateBasis& current_parent_basis, const CameraPose& parent_from_child);`, `std::optional<TailAnchorLookup> LookupTail(int frame_id, int prepared_through_frame_id, MapCoordinateEpoch base_epoch) const;`, `size_t size() const noexcept;`.

AddRoot is allowed once, with valid nonnegative ID/nonzero session/finite proper SE3. Append requires an existing parent ID, strictly increasing new frame ID, the same session, and nondecreasing birth epoch relative to the last appended node. current_parent_basis is the caller's actual current graph basis (its epoch may be newer than the parent's immutable birth epoch); its anchor ID identifies the parent. Compute and cache child basis with the existing Compose(Inverse(parent_from_child), current_parent_basis.graph_pose) order; assign new frame ID and the supplied current epoch. Validate input and derived pose with existing finite/orthogonality/determinant<=1e-6 criteria, without normalizing/changing transforms. Never use a live BA pose implicitly. No need to prove that a supplied valid parent pose is the current published pose; later MapReadView/coordinator owns that admission.

LookupTail is for an unknown-to-prepared-root **tail** only: frame ID must exist and exceed the supplied prepared prefix; prefix -1 denotes empty coverage, below-1 is invalid. A covered input is an invalid_argument (callers read a prepared anchor directly instead). Wrong session/zero session or an uncovered node born outside base_epoch is invalid_argument. Return nullopt only when this valid tail has no ancestor in the covered prefix. Return its nearest covered ancestor and the ORIGINAL requested node's cached graph basis at birth, whose epoch must equal base_epoch. Return values only, no mutable references or chunks. Caller later computes inherited right correction K from prepared ancestor's base/corrected graph poses and applies it to the returned current-base graph pose; this task does not multiply K or update existing nodes.

Use binary-lifting parent slots; each jump records the oldest birth epoch of the traversed child nodes, excluding the endpoint ancestor. Because session is fixed and birth epochs are monotone along parents, checking the jumped child range plus the final child against base_epoch rules out an uncovered old epoch without walking the suffix. Epoch of the covered endpoint may be older and must NOT be rejected. Count every inspected jump-table slot/level in jump_table_probes, including non-taken slots; the loop must be bounded by the source node's table height, with no subsequent edge-product or epoch-validation walk. A simpler equivalent range-epoch representation is allowed if the same tests/counter establish the bound.

Keep stable node slots and ID→slot lookup. Prepare all fallible allocations before committing an append, or implement a rollback that gives invalid/bad-allocation inputs the strong exception guarantee. A vector of individually owned immutable nodes permits reserve-before-ID-insert and nonthrowing final unique_ptr insertion; avoid copying all existing nodes on each Append. No thread safety is promised: frontend and archive later own separate indexes and communicate value packets.

- [ ] **Step1 — Add tests and verify RED.** Register only the new existing test source/target first. Configure, format/check, then build the target to verify missing header/function failure. Keep raw rc/output.
- [ ] **Step2 — Implement the exact interface.** General noncommuting three-edge chain, sparse IDs and a branch must resolve nearest actual covered ancestor. Returned cached graph basis matches an independent sequential Compose(Inverse(E),B_parent) oracle exactly; inherited-right-correction use agrees geometrically within1e-12 with propagating the corrected ancestor down that short chain. Same-epoch reads do not reconstruct cached values. Do not introduce an estimator flag.
- [ ] **Step3 — Add epoch/complexity/rejection tests.** Root0/child5 born epoch0; after prefix5 commit, append12/25 born epoch1 using corrected current parent basis. Query25 at prefix5/base1 succeeds; at prefix0/base1 rejects because uncovered5 was born epoch0. Include empty-prefix/no-ancestor, covered-query rejection and unknown IDs. Build8193-node chain with sparse IDs, query its far tail at several prefix positions, assert correct nearest ancestor and probe count<=2*ceil(log2(size))+2 (probes, not wall time). Negative IDs, duplicate/backward IDs, unknown parent, repeated root, append to empty, bad session/decreasing epoch, nonfinite/reflection poses each leave prior size/known lookup/cache unchanged; separate preconditions so one rejection cannot mask another.
- [ ] **Step4 — Required verification.** format then format-check, build `extra_tail_anchor_index_test`, `extra_map_coordinates_test`, `extra_async_loop_graph_test`, `extra_async_loop_correction_test`. Enumerate and actually run four CTests with `cmake -E chdir <absolute-build> ctest --output-on-failure -R '^(extra_tail_anchor_index|extra_map_coordinates|extra_async_loop_graph|extra_async_loop_correction)$'`. Four actual passes required. No full MH01 rerun for this unused helper.
- [ ] **Step5 — Freeze and review.** Report six-file diff, production/test line counts, original RED/GREEN evidence, full updated source manifest and six-file archive. Preserve old artifacts, stop edits during independent Sol spec/quality review. Record accepted checkpoint before storage/view/retirement implementation. No git commit or ROOT algorithm transfer yet.

## Self-review

This subtask covers only fast new-tail ancestry plus stored current-base pose and epoch coverage. It intentionally does not create immutable map roots, aliases/observers, journal/ACK or frontend adapters. All five review inputs have explicit tests; runtime callers must satisfy prepared-prefix and current-parent admission prerequisites. Geometry1e-12 is a unit oracle, not an epsilon for the estimator's strict metrics. Complexity counts all query table probes rather than claiming realtime from wall-clock unit tests. The preflight's cached-current-base alternative is used to avoid regrouping long transform products.
