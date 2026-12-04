# Local BA budget recovery

Spec: docs/superpowers/specs/2026-11-15-local-ba-budget-recovery.md

## Global Constraints
- Preserve existing uncommitted B3 work; no commit/push/cleanup.
- Change one production factor per experiment. Legacy remains default and unchanged.
- Active cap remains 3/4; historical cap becomes total minus actual active scans; total construction <=24000 for default budget. Candidate score <=24000 separately.
- No candidate/ranking/filter/fixed pose/solver/noise/global iteration changes in round1.
- Format, format-check, build, related tests in that order. Final fullsuite via cmake -E chdir build ctest --output-on-failure.
- Keep all prior result artifacts immutable. No GT for raw means ATE unavailable.

### Task 1: Minimal budget correction and regression evidence
Implement source change in local_ba_neighborhood.cpp after a RED regression in tests/keyframe_local_ba_neighborhood_test.cpp. Update exact budget assertions and README. Copy verify_neighborhood.py/test into experiments/local-ba-recovery-261115 with new historical upper bound and valid reclaimed plus invalid overtotal cases. Do not change B3 helpers. Read source/header/tests/CMake first. Capture commands and outputs, self-review; report .superpowers/sdd/2026-11-15-local-ba-budget-recovery/task1-report.md. Root owns datasets; implementer owns build until released. No nested agents.

### Task 2: Root experimental validation and causal assessment
After scoped spec+quality review, freeze source/binary identity and run sameconfig temporal MH_01, evaluate stages and final RPE. Run covisibility and raw GUI as required; verify new budget counters with recovery helper. Compare frozen oldB3 runs, retain explicit singletrial limitation. If further hypothesis required, record before changing. Run final ordered checks/fullsuite and final review, record actual improvements and failures.

### Task 3: Optional two-pass global BA after measured diagnosis
Spec追加第2轮优先于Task1 round1限定。实现config.global_ba_passes默认1、范围1..2和CLI --global-ba-passes，passes2 requires global_adjustment。全局finish按轮重建剪枝后的Bundle，snapshot/ordinaryrefine在所有轮之后；进度总量迭代*passes；summary及README可追踪。默认单轮及locallegacy保持。测试RED→GREEN，实际受控外点/顺序一轮归档两次对照二轮生产路径，覆盖raw+rectified接受、非法earlyreject、summary、help、stage/取消。遵循先相关源码/头/测试/CMake、format→format-check→build→定向测试。报告task3-report.md；implementer短期独占build，root不跑数据。不得提交或嵌套agent。

### Task 4: Root final data and regression verification
Task3 scoped review后冻结最终binary/source。先相同online_map生产路径passes2重放验证30+30等价，后真实MH两局部模式各完整运行passes2，独立记录是否因异步输入变化仍稳定。raw covisibility重复（含冻结oldbinary对照若复现失败）不得隐瞒原1622帧失败。最终format/format-check/build/fullsuite（188+新增测试），独立wholebranch审阅，证据/指标/失败实验/局限完整归档，不默认开启新局部策略或全局2轮。
