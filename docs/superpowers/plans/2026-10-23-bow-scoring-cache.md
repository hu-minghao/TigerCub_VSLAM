# BoW scoring cache implementation plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development. No Git writes.

**Goal:** Reduce repeated validation/container construction in loop-place scoring while keeping scores, retrieved candidates and estimator behavior unchanged.

**Architecture:** Immutable prepared sparse words own the existing LoopWords plus optional native FBoW representation. Each historical operand is prepared once on insertion, each eligible query once per Query; call the identical native scoring function. The original direct Score overload remains unchanged as an independent equivalence reference.

**Tech Stack:** existing C++17/OpenCV/FBoW optional backend; no dependency changes.

**Spec:** existing feature-balance-speed design, user-authorized bounded Autoresearch, latest algorithm-efficiency-first instruction; detailed source audit in experiments/frontend-balance-speed-261023/bow-cache-design-audit.md. This is an internal efficiency factor, not a new async architecture.

Planning/critical review: GPT-6.1 Sol. Implementation/build/tests: implementer GPT-6 Luna.

## Global constraints

- Develop on MH01 only; KITTI only after full MH01 realtime validation.
- Candidate 4, one factor only: scoring representation reuse. OpenCV fixed1, all solver threads/iterations, ORB, geometry, age gates, query limit and feature budget unchanged.
- Original /tmp/vslam_frontend_261023 source/binary/build and all prior evidence remain immutable. New corrected isolated copy /tmp/vslam_bow_cache_261023_fix1 (parent-verified660 files); ROOT product source untouched. Copy bytes, do not hardlink writable files. Do not run format against ROOT.
- Current full6 source control completed, strict nonregression failed on tiny numerical differences; it is not the accepted base. Use original P0/1-thread control. No more thread sweeps.
- C++ .cpp<=500 lines. New test goes into PROJECT_FORMAT_FILES/appropriate source list and CTest. Format then format-check then build/tests.
- Strict precision guard, fixed3555 segments/3638 truth coverage, original evaluator and test data unchanged. No numerical tolerance added after seeing results.
- Max10 candidates and stop3 consecutive failed completed candidates. P1 rejected; t4 speed-only pending never promoted; full t6 rejected; next failure triggers stop/report.

## Review focus

- Invalid weights must still be rejected before Query zero-limit/empty return, duplicate Insert must retain precedence.
- Cached words must not alias mutable caller input; copies of LoopPlaceIndex must retain existing valid copy semantics.
- Exact native score and retrieval order, strict10s boundary, zeros/disjoint words, ties/top10 and Clear/reinsert.
- Optional no-FBoW build must compile and retain the same fallback score.
- Compare independent original direct scorer with new prepared scorer; do not rewrite both paths into the same implementation and call that an equivalence test.

### Task 1: Cache immutable scoring operands

**Files (inside new isolated source tree):**
- Modify src/extras/vslam_keyframe_localization/loop_bow.h and .cpp.
- Modify src/extras/vslam_keyframe_localization/loop_place_index.h and .cpp.
- Create tests/keyframe_bow_cache_test.cpp.
- Modify CMakeLists.txt and cmake/Extras.cmake only for new test registration/format coverage.

**Interfaces:** Add public nested LoopVocabulary::ScoringWords with opaque Impl, copyable immutable storage via shared_ptr<const Impl>, const LoopWords& words() const, private construction via LoopVocabulary::PrepareScore(const LoopWords&). Add static Score(const ScoringWords&, const ScoringWords&). Preserve existing Score(const LoopWords&, const LoopWords&) body unchanged. Empty/invalid moved-from prepared values must fail explicitly rather than dereference null. Record owns ScoringWords, not a duplicate LoopWords map.

- [ ] Read named existing source/headers/tests/CMake and verify fresh copy byte identity; cite existing123/123 baseline evidence and hashes without rerunning unchanged full suite.
- [ ] Write failing independent test with expected original direct scores and original retrieval reference. Compare score doubles exactly for deterministic sparse fixtures (zero/empty/disjoint/identical/mixed/very small positive weights), all LoopPlace fields and final order for varied timestamps, ties and limits. Assert input mutation after preparation/Insert does not mutate cache; copy index then Clear original leaves copy intact; Clear/reinsert works. Assert invalid query with limit0 still throws and duplicate+invalid Insert precedence. Verify move safety.
- [ ] Run the new test against unmodified baseline, confirm missing API/test failure, preserve red log.
- [ ] Prepare validated LoopWords copy plus native map in exactly the existing ordered insertion/float conversion sequence. Score prepared operands with same fbow::BoWVector::score or same original fallback. Only validate during preparation; stored state is immutable. Leave original direct Score unchanged.
- [ ] Insert prepares before any index mutation; retain duplicate check precedence and original postings/order. Query validates before early returns; lazily construct std::optional<ScoringWords> on first age-eligible record, reuse it and record cache. Keep candidate collection, long-double age subtraction/strict10s comparison, score>0, sort comparator and limit code unchanged.
- [ ] Register one new test executable linked to production library, plus a fallback executable from same test and loop_bow.cpp/loop_place_index.cpp compiled without KEYFRAME_WITH_FBOW and linked to OpenCV core. Test owns no dependency on detector/ORB; no vocabulary file needed. Cover both in format lists; no config/test-data changes.
- [x] Run isolated format, format-check, full build. Run new two tests and related place-index/detector/loop regressions, then full CTest once for changed final tree. First inspect actual test registration names. Use cmake -E chdir /tmp/vslam_bow_cache_261023_fix1/build ctest --output-on-failure (CTest3.16). Never run ROOT build by accident.
- [x] Provide diff, source hashes, commands/logs, line counts and self-review. No native performance/full dataset experiments until main releases exact frozen candidate. No commits/push.

### Task 2: Main-controlled single-factor measurement

- [x] Independent scoped code review of this change, resolve findings, freeze new Release identity; old freeze remains intact.
- [ ] Existing native benchmark flags/evaluator/coverage retained, OpenCV1 in both builds. Original and candidate are intentionally different frozen binaries/source; compare artifacts independently using existing validators, verify only allowed cache/test changes, equal dataset/compiler settings/argv flags, before/after identities and nonoverlap. Do not pretend same-binary comparison.
- [ ] Three paired interleaved first400 runs per build using existing runner and separately frozen batch/release records, then compare medians using existing speed_guard. Inspect total mean/p95 and loop-stage mean/p95; final work separate. Record peak memory. No changing convergence/iterations/features to earn speed.
- [ ] Full MH01 candidate only if local correctness and speed evidence justify; compare to existing original full P0 precision on unchanged fixed support, explicitly cross-build. Strict six-metric nonregression and full-frame completeness required. No KITTI. If invalid or ineffective, retain artifacts and discard candidate changes from deliverable; original source is preserved.
- [ ] Update task_plan/findings/progress/classic log, count failure/keep without resetting max10 or stop3. Real-time target full mean/p95<=50ms, not a shortened prefix claim.

## Main self-review

Scope constrained to one representation-lifecycle factor, exact score path and candidate logic retained, copy compatibility and fallback tested, old results immutable, algorithm efficiency prioritized. Memory increases by one native sparse map per historical keyframe; record that tradeoff. Fresh copy/build paths and no parallel native jobs avoid the prior wrong-cwd and measurement contamination risks. No Git writes or final-source synchronization during this experiment.
