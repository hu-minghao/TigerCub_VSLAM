# B3 Local BA Neighborhood Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [x]`) syntax for tracking.

**Goal:** 保证固定历史边界实际连接自由活动状态，并在相同预算下提供连续历史与共视/有效基线选择的独立对照。
**Architecture:** 保持旧选择器默认不变；LocalBaBudget 新增策略枚举，在 SelectLocalBundle 分派到独立邻域组件。三个模式 legacy/temporal/covisibility，其中后两种共享扫描、连通和合并契约，唯一差异是历史候选排序。生产层只在后台稀疏 BA 支持新策略。
**Tech Stack:** C++17、Eigen、Ceres、CMake、现有 CTest 与 Python 数据验收工具。
**Spec:** docs/superpowers/specs/2026-11-15-local-ba-neighborhood-design.md

## Global Constraints

- 旧策略默认保留，与 `--defer-local-ba` 正交；针孔与原始鱼眼共用策略，各自观测因子和噪声不变。
- 活动关键帧、最早活动固定锚点、正式接纳、调度顺序、求解迭代不变；固定历史位姿不合并更新。
- 默认 6000 点、24000 次窗口观测扫描；有历史候选时活动 18000/历史 6000，无历史集合或 fixed_frames=0 时活动一次全额。一般预算按总额3/4和余数计算。
- 活动窗口之前最多最近64个历史候选；评分最多24000次观测扫描，非法/重复项也计费，评分与窗口扫描分别统计，额外成本明确可见。
- 候选共享点必须在自由活动帧有实际保留观测；有效基线以世界单位视线叉积模长平方均值衡量，与该点最新自由活动观察者比较；同分按新近帧优先确定性排序。
- 评分或历史收集失败不补扫、不二次评分；无历史约束明确降级。只保留实际有共享残差的历史帧。
- 新策略拒绝 no-BA/dense/async-loop/replay；不修改同步/dense旧选择器、全局 BA、噪声/异常值参数。
- cpp不超过500行；新增文件注册格式/编译；format→format-check→完整build -j2→相关测试；root串行跑完整回归/重数据。
- 不自动提交新 B3 修改，不push，不删除工作区或快照；B1/B2a已提交 e1a5bd0。

## Review Focus

1. 预算耗尽/无效/重复观测必须消耗硬扫描预算，不能藏全历史扫描（Task1）。
2. 锚点独有共享点不算连接自由活动状态，空边界不能伪报约束（Task1）。
3. 远点/纯旋转/零射线避免NaN，确定性排序不得靠针孔视差（Task1）。
4. 非连续历史帧的compact索引、keep_mask与owner合并不损坏全局观测（Task1/2）。
5. 非法配置在创建输出前拒绝，GUI透传，关profiling仍配置可追溯（Task2）。

### Task 1: Bounded selection core and deterministic solver verification

**Files:** Create src/extras/vslam_keyframe_localization/local_ba_neighborhood.h/.cpp, tests/keyframe_local_ba_neighborhood_test.cpp (必要时拆测试TU); modify tracking_budget.h, local_bundle_budget.h/.cpp, CMakeLists.txt, cmake/Extras.cmake, tests/CMakeLists.txt.
**Interfaces:**
- `enum class LocalBaNeighborhood { kLegacy, kTemporal, kCovisibility };` in tracking_budget.h; append `LocalBaNeighborhood neighborhood = LocalBaNeighborhood::kLegacy;` to LocalBaBudget to preserve existing aggregate {fixed,points,observations}.
- `LocalBundleSelection SelectNeighborhoodBundle(const std::vector<StereoFrame>& frames, const std::vector<Landmark>& points, const std::vector<int>& keys, int window, const LocalBaBudget& budget);` in new header; no dense path. SelectLocalBundle validates then dispatches nonlegacy; nonlegacy+dense throws invalid_argument. Unknown enum rejected.
- Add LocalBaStatistics field `LocalBaNeighborhood neighborhood = LocalBaNeighborhood::kLegacy;` for per-window diagnostics, plus fields: candidate_frames, candidate_scans, active_scans, historical_scans, historical_observations, historical_shared_points; bool candidate_scan_truncated, no_historical_constraint; double selection_ms. These refer to actual work, not theoretical selected counts. Legacy extra fields may remain zero; selection_ms may be measured for both. All downstream calls compile unchanged.

- [x] Read source/header/tests/CMake; write missing API / real behavioral RED tests and capture failing commands to plan workspace report. Tests must expose old starvation with >24000 active obs while new strategy retains actual shared history; temporal vs covisibility selects known different frames at identical budgets; tie score separates useful baseline vs pure rotation; no historical/fixed=0 full allowance; no matching candidate no refill; invalid/duplicate scanning capped; free-state connectivity excludes anchor-only points; exact compact global IDs and rejected observations correct; no mutating source during selection.
- [x] Implement activity collection using existing newest-first round-robin semantics and original ordinal mapping, cap slots/points/scans. Reserve 1/4 for history if candidate set structurally nonempty. Collect free activity point/latest observing camera data only from actual retained features, excluding fixed earliest activity anchor.
- [x] Score <=64 prior KF using newest-first round-robin with total24000 reads so one prolific frame cannot hide all candidates; unique valid shared point count per candidate, finite valid rays for baseline statistic. Rank temporal by recency, covisibility by count then baseline then recency; no new threshold to silently remove one-point candidates. Both modes score same inputs/cost. Keep at most fixed_frames positive-score candidates.
- [x] Collect historical features with own round-robin6000 cap, shared selected slots only; count invalid/duplicates and nonmatching reads; keep original observation ordinals; remove empty historical slots, order retained historical frames chronologically, activeframes unchanged; active_begin=actual historical count, fixed_count=active_begin+1. Usability preserves existing>=30points/>=60obs/free/fixed tests; no historical is explicit fallback not automatic skip.
- [x] Add real factory/SolveWindowBundle verification: historical poses unchanged; controlled historical observation perturbation influences free activity geometry; merge updates only selected activity poses/selected points, keep-mask applies exact original observation indices; pinhole/raw factory compatible where fixtures permit. Invalid budget/enum/dense reject deterministically. Don't loosen old tests.
- [x] Run format, format-check, fullbuild -j2 then `cmake -E chdir build ctest --output-on-failure -R 'extra_(local_ba_neighborhood|tracking_budget|versioned_bundle|local_ba_scheduler|backend_load|feedback_validation)'`; record all failures/warnings. Root owns fullsuite/datasets later. Write report, no commit. Task review must pass before Task2.

### Task 2: Production configuration, telemetry and GUI integration

**Files:** Modify euroc_cli.cpp, stereo_pipeline_config.cpp, stereo_run_summary.cpp, frontend_telemetry.h/.cpp (split new diagnostic TU if size warrants), README.md, tests/keyframe_pipeline_config_test.cpp, tests/keyframe_raw_runtime_test.cpp; add tests/keyframe_neighborhood_pipeline_test.cpp plus CMake registrations as needed. Avoid unrelated files.
**Interfaces:** Consumes Task1 LocalBaBudget.neighborhood and new LocalBaStatistics. Existing pipeline already passes local_ba_budget into worker; keep this route, no new camera-specific code.
- CLI `--ba-neighborhood legacy|temporal|covisibility`; default legacy; unknown missing values invalid. Expose helper enum-to-string if needed in neighborhood module, exact label strings above.
- run.json add `local_ba_neighborhood` object: mode, candidate_frame_limit64, candidate_scan_limit24000, construction_scan_limit=current max_observations, actual max counters and cumulative submitted-window historical observations/shared points/no-history count/truncated count as available. All summaries finite; meaning distinguish maximum vs sum.
- Profiling new lazy `local_ba_neighborhood.csv` (do not alter existing backend_load27/schedule11 contracts), on submitted or skipped selected windows only (avoid apply doublecount): frame,event,mode,candidate_frames,candidate_scans,active_scans,historical_scans,historical_frames,historical_observations,historical_shared_points,candidate_scan_truncated,no_historical_constraint,selection_ms. Legacy need not emit new diagnostic. Statistics collection must work even profiling off; checked logging/flush cost accounted before frontend total.

- [x] Write/observe RED config tests unknown enum/string and forbidden noBA/dense/async-loop/mapInput before output; raw and rectified allowed, defer independently on/off allowed. Test actual CLI parse (existing binary invocation if no public parser) rather than only config structs.
- [x] Wire CLI enum and help, startup validation. Existing owner/worker budget route uses enum; verify production actual window metrics reflect strategy. Preserve old default source order.
- [x] Implement separately bounded profiling diagnostics and cumulative summary. Tests real production small synthetic pinhole/raw (same existing synthetic runtime fixture route), assert actual submitted window shared history where data offers it; no-profile diagnostics absent but run.json mode/counts correct; disabled default baseline unchanged.
- [x] Extend existing extra_raw_runtime_test optional trailing args to accept neighborhood modes alongside --defer-local-ba for full real GUI later; no changing controls or outputs. README explain three modes, budgets(extra scoring cost), independence, examples with GT remain valid.
- [x] Format→format-check→fullbuild -j2→new tests plus config/scheduler/raw runtime/backend load/telemetry regressions. Report no commit. Independent task review, then wholebranch review.

### Task 3: Root-owned staged single-factor acceptance

**Files:** experiments/local-backend-b3-261115/{task_plan,findings,progress,acceptance}.md and reproducible helper if required; results/local-backend-b3-261115/ (ignored); autoresearch/classic-261115-b3/ bounded ledger.
**Interfaces:** Production CLI --ba-neighborhood, run.json/csv Task2, existing evaluation scripts and prior exact B2 command/config.
- [x] After review/fixes freeze exact source and binaries before root fullsuite; run once full `cmake -E chdir build ctest --output-on-failure` (ctest --test-dir unsupported on installed version). Preserve logs, failures; no concurrentbuild/heavydata. Root owns test command.
- [x] Establish current legacy controls MH_01 full and rawGUI1927, same settings from results/local-backend-b2-261113/logs/{deferred-mh01,baseline-raw-gui-full}.json but choose defer setting constant for all3modes (off recommended to isolate B3; do not compare different schedulers). Freeze identities and save exact argv/output/exit.
- [x] Round1 compare legacy→temporal MH andraw: boundary real residual coverage/functional success primary, existing quality thresholds retained; measure costs honestly. Round2 temporal→covisibility samebudgets/config: investigate actualdifferentselection and quality/latency. Maximum2planned rounds; no parameter tuning spree, no morethan10/3withoutprogress. Old production default remains legacy irrespective results. Do not claim speedup from one timing run.
- [x] Run existing MH evaluator online/final ATE/RPE coverage, strict CSV/counter bounds and shared-history checks; raw functionalGUI/export/pixels/controls and noGT report. If quality regression makes a mode unsuitable, preserve opt-in strategy only if functional contractholds and report rejected-for-default; don't silently replace working legacy or relax gates.
- [x] Verify final source/binary identity unchanged, gitdiffcheck; acceptance documents metrics/deltas/failed experiments/skills and nextstep. Preserve uncommittedB3; no automatic push/merge/cleanup.
