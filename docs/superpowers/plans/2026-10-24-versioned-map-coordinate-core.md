# Versioned map coordinate core implementation plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development. Execute one task at a time and report evidence before the next task.

**Goal:** Pin the approved graph-coordinate and numerical-cache semantics in a small tested value layer before replacing estimator map access.

**Architecture:** This is B1a, a dependency of the broader B integration draft, not the complete map archive. Pure value functions express world→camera poses and hosted/no-host points against a graph basis; same-epoch reads return the cached original world values exactly. Existing estimator execution and CLI remain unchanged.

**Tech Stack:** C++17, existing Eigen/CameraPose/Compose/Inverse; no new dependency.

**Spec:** `../specs/2026-10-24-versioned-local-global-map-design.md`; binding protocol rulings in `2026-10-24-versioned-map-integration-draft.md` and `../../../experiments/frontend-backend-separation-261024/versioned-protocol-preflight.md`.

**Models:** plan and critical review: main GPT-6.1 Sol; C++ implementation/build/tests: implementer GPT-6 Luna.

## Global constraints

- Execute only after the sealed Stage A full control/candidate pair and evaluations have ended, and main has recorded the keep/revert outcome and the resulting physical source checkpoint. Do not change the running candidate or rerun its experiments.
- Use the isolated candidate selected by main; no ROOT algorithm edits, git mutations, pushing, or overwritten preexisting changes. Checkpoint via manifests/tar.
- C++17, Google/.clang-format, feature cpp at most500 lines. Register every new source/header/test with PROJECT_SOURCES/PROJECT_FORMAT_FILES as appropriate.
- Required validation order: format, format-check, build, relevant tests. Build under /tmp. CMake3.16: run CTest from the absolute build cwd; do not use --test-dir.
- No precision/real-time claim follows from dormant domain helpers. Original six + online two strict metrics, fixed support/evaluators and frontend mean/p95≤50ms gates remain unchanged for later integrated B experiments.
- No online global BA, factor removal, solver settings, observation ordering, feature thresholds or loop acceptance changes. No implicit conversion to whole map vectors.
- This task defines coordinate values only. Root/chunk storage, aliases/all-frame observer indexes, queues, ACKs, host selection, retirement and frontend adapters belong to following B tasks; do not implement generic infrastructure here.

## Review focus

- Noncommuting SE3: order must match existing world→camera graph correction; translation-only tests are insufficient.
- Same-epoch cached numbers: unchanged points/poses must not accumulate round-trip noise during repeated reads or a no-op local write.
- Local BA moves a host camera: unrelated hosted points and ordinary frames remain fixed in world; from_anchor remains unchanged.
- Geometric host changes/no host: same-epoch rehost preserves world exactly, without changing photometric identity; no-host points ignore global corrections.
- Bad/cross-session/stale basis: reject before any caller-owned record changes; ordinary advancement does not masquerade as a new global epoch.

---

## Task B1a: coordinate values and frozen ordinary relation

**Files:**
- Create `src/extras/vslam_keyframe_localization/map_coordinates.h` and `.cpp`.
- Create `tests/keyframe_map_coordinates_test.cpp`.
- Modify `CMakeLists.txt` registration only, `cmake/Extras.cmake` keyframe_stereo source list only, `tests/CMakeLists.txt` to register `extra_map_coordinates_test` / `extra_map_coordinates` linked to `keyframe_stereo`.
- Do not edit euroc types, pipeline, optimizer, graph correction, fusion, CLI or runtime behavior in this task.

**Interfaces (namespace keyframe):**

- `struct MapCoordinateEpoch { uint64_t session; uint64_t global_epoch; };` Session zero is invalid; epoch zero is valid. All epoch fields default to0; anchor IDs default to-1, poses to identity and Vector3 fields to zero so default value records contain no uninitialized Eigen data (a default invalid record must still be rejected by Resolve).
- `struct GraphCoordinateBasis { int anchor_id; MapCoordinateEpoch epoch; CameraPose graph_pose; };` A basis identifies a KF and its graph pose B, not its BA-updated live pose L.
- `struct MapPoseCoordinates { int anchor_id; MapCoordinateEpoch cache_epoch; CameraPose relative; CameraPose world_cache; };` relative is L inverse(B) for a KF or F inverse(B) for an ordinary frame.
- `struct MapPointCoordinates { int anchor_id; MapCoordinateEpoch cache_epoch; Vector3 graph_position; Vector3 world_cache; };` anchor_id=-1 denotes no host, with world_cache authoritative and graph_position initialized to zero; otherwise graph_position=B P.
- `struct FrozenAnchorRelation { MapCoordinateEpoch epoch; CameraPose from_anchor; };` This value is explicitly updated at birth/accepted PGO, never on a local BA write.
- `MapPoseCoordinates CaptureMapPose(const CameraPose& world, const GraphCoordinateBasis& basis);`
- `CameraPose ResolveMapPose(const MapPoseCoordinates& value, const GraphCoordinateBasis& basis);`
- `MapPointCoordinates CaptureMapPoint(const Vector3& world, const GraphCoordinateBasis& basis);`
- `MapPointCoordinates CaptureUnhostedMapPoint(const Vector3& world, MapCoordinateEpoch epoch);`
- `Vector3 ResolveMapPoint(const MapPointCoordinates& value, const GraphCoordinateBasis& basis);` ResolveMapPoint validates every supplied basis, including for unhosted input: valid nonnegative ID and finite valid SE3. For unhosted input only its session/epoch affect the result; its valid anchor/pose do not change world_cache.
- `MapPointCoordinates RehostMapPoint(const MapPointCoordinates& value, const GraphCoordinateBasis& previous_basis, const GraphCoordinateBasis& next_basis);` Both supplied bases must have the same current epoch/session. previous_basis resolves the old host; next_basis is the newly selected host. A same-epoch cached input is copied as the exact world_cache into the returned record before computing its new graph_position. Unhosted input may acquire a host. Dropping the final host is represented by resolving then CaptureUnhostedMapPoint; no arbitrary correction of an unhosted point.
- `FrozenAnchorRelation CaptureFrozenAnchorRelation(const CameraPose& ordinary_world, const CameraPose& live_anchor_world, MapCoordinateEpoch epoch);` Return F inverse(L) using the existing Compose/Inverse order. An accepted PGO caller explicitly captures again using its corrected F/L. Local BA does not invoke this function to update old ordinary relations.

Capture returns value records; local writes use Capture with the new original world solver result and the current graph basis. It replaces local state, never multiplies a previous local delta into it. No mutable references escape and these functions do not allocate history or query a map.

Resolve validates same session, matching hosted anchor ID, nondecreasing global epoch and finite valid SE3/point values. Use the same existing SE3 validity criterion: finite, orthogonality norm≤1e-6, determinant error≤1e-6. Bad IDs (<0 for a basis, <-1 for a point), invalid session and decreasing epochs throw std::invalid_argument. Same-epoch Resolve returns the world_cache directly, with no world/basis round-trip. At a later accepted epoch, pose resolves as relative*B_new and hosted point as inverse(B_new)*q, using existing CameraPose operations. This is a pure coordinate result, not a promise of bitwise equivalence to legacy cross-epoch correction; integrated numerical policy and strict metrics remain later gates.

Rehost requires both basis epochs equal and returns a record in that epoch. Do not increment any global counter here. No whole-map materialization, root publication or history-chain ownership is implied by accepting a later basis; the coordinator must enforce the binding epoch/coverage prerequisites before callers can construct such a basis.

- [ ] **Step1 — Add focused failing tests.** Use existing standalone Require/throw harness. Assert: original cached double values returned exactly over1000 repeated same-epoch reads; general noncommuting SE3 KF/point/ordinary correction, with live L distinct from graph B, agrees with independently evaluated legacy formulas within1e-12; a BA Capture of a changed live KF leaves existing point/ordinary coordinates and frozen relation world outputs unchanged; a selected point Capture reflects its new world value exactly; same-epoch rehost gives identical cached world coordinates with correct new q; no-host point remains identical through a nontrivial correction; two sequential general corrections and a tail inherited-right-correction example match independent expected geometry; CaptureFrozenAnchorRelation returns birth F inverse(L), stays unchanged through BA, and explicit accepted-PGO recapture matches corrected F inverse(L_BA), distinct from the birth relation after a genuine anchor BA change. Add invalid/cross-session/decreasing-epoch/wrong-host cases with an unchanged source-record assertion.
- [ ] **Step2 — Register the test and verify RED.** At RED register only the test target/source; register map_coordinates.cpp in Step3 when it exists, so configuration is valid. Configure the selected /tmp candidate build, run format then format-check for the newly registered existing test source, and build `extra_map_coordinates_test`; record the expected missing header/function failure. Do not change an algorithm setting to make the test pass.
- [ ] **Step3 — Implement only the value interfaces above.** Keep cpp under500lines; if shared validity helpers are needed keep them private in this cpp. Use value returns and existing Compose/Inverse. Do not wire estimator calls yet.
- [ ] **Step4 — Run required formatting and build.** `cmake --build <build> --target format`, then `format-check`, then build `extra_map_coordinates_test` and `extra_pose_graph_test`, `extra_async_loop_correction_test`, and `extra_online_odometry_test`. Record exact paths and exit codes, with no simultaneous timing experiment.
- [ ] **Step5 — Verify GREEN and compatibility.** `cmake -E chdir <absolute-build> ctest --output-on-failure -R '^(extra_map_coordinates|extra_pose_graph_core|extra_async_loop_correction|extra_online_odometry)$'`; first inspect CTest enumeration and require all four named tests to exist and execute; zero-test success is invalid. No new MH01 full run is warranted while this layer is dormant.
- [ ] **Step6 — Report/checkpoint and independent scoped review.** Report files, line counts, format/build/tests and any RED/GREEN failures. Main verifies unchanged estimator paths, reviews spec + quality, and records the physical file manifest/diff. No git commit. B1b read-view/ownership/index interfaces are designed separately before dispatch; do not claim the full archive or frontend/backend separation is complete.

## Self-review

Spec coverage in this bounded subtask: graph coordinates, world cache preservation, local-write replacement, no-host and host rebind, frozen from_anchor semantics. All five review inputs have explicit tests. The approved complete protocol remains covered by the dependent B1–B6 plan; this task intentionally does not implement storage/threads/observers or satisfy its integration gates. Concrete argument/return types are consistent within this plan. No metric threshold or test data changes.

Independent narrow plan check: `../../../experiments/frontend-backend-separation-261024/coordinate-core-plan-preflight.md` accepted the bounded scope; both no-host validation and RED-registration clarifications incorporated, plus the discriminating L≠B/frozen-relation test inputs.
