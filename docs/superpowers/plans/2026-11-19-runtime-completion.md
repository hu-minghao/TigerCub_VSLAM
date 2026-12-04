# Runtime Completion and Precision Diagnosis Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task.

**Goal:** Finish five consecutive complete runs per dataset, retain the separate 3cm precision failure, and design the next causal precision experiment before M2-B.

**Architecture:** Reuse the unchanged full-sequence runner and frozen product binaries. Validate the existing two complete runs and append three new independent runs, retaining both runtime and accuracy verdicts. Precision research remains read-only during timed runs; no new estimator policy is introduced.

**Tech Stack:** Python orchestration, existing C++17/OpenCV/Ceres/Qt binaries and evaluators.

**Spec:** Existing `docs/superpowers/specs/2026-11-18-stability-recovery-design.md`; user confirmed five full runs per dataset plus controlled BA stress and MH online/final SE3 ATE<=0.03m, then authorized starting the stated sequence. Runtime/accuracy are reported separately; overall success still requires both.

## Global Constraints

- Preserve original round2 precision failure and all raw artifacts. No retry count reset, threshold relaxation, GT-based output selection, or change of dataset/BA parameters.
- CLI and raw-GUI SHA must match `results/stability-261118/fixed6096711/round-1/binaries/manifest.json` before and after every run, including the actual saved binary bytes.
- Each dataset must cover 3682 MH or 1927 raw frames, complete trajectories, successful runtime controls/evaluation, valid final map statistics and independent audit.
- A precision-only failure may continue runtime evidence collection. Any functional/process/timeout/integrity failure stops immediately. Final overall exit status remains failure while any ATE exceeds0.03m.
- No builds or other heavy solvers while timed full runs execute. Existing 202 regression and160 controlled executions remain recorded; do not invent new counts.
- This stage does not start M2-B point retirement or change tracking/BA membership/noise/threads.

## Review Focus

- Existing round2 overall failure must not be mislabeled runtime failure or omitted from the five-run precision verdict.
- Missing frames/evaluation/audit or nonfinite ATE must never yield overall success.
- Unchanged source paths do not prove unchanged binaries: check frozen and current bytes.
- Never overwrite a prior label/output. A timeout must record failure and clean up only its own child process group.
- Raw has no GT: report runtime/repeatability, never invented ATE.

## Task 1: Append three verified full runs

**Files:** `experiments/stability-261118/complete_runtime.py` and a small integrity self-check if needed; no product/CMake edits.

**Consumes:** Existing unmodified `run_stability.py LABEL 1`, round1/2 artifacts, actual evaluator/audit schemas.
**Produces:** New unique output records and a five-row report with `runtime_passed`, `accuracy_passed`, `overall_passed` and all evidence paths.

- [ ] Validate original round2 as complete runtime but failed precision using real saved files; reject missing output, invalid frames, hash mismatch and nonfinite metrics using temporary fixtures.
- [ ] Execute child runner sequentially for rounds3–5. Continue on a validated precision-only exit; stop on any other failure. Retain argv, exit, wall time and cleanup on timeout.
- [ ] Run syntax/integrity checks and mandatory format -> format-check -> incremental build; root reviews driver before launching the only timed campaign.
- [ ] Verify all five rows, map audits, identical binaries, controlled test evidence and separate precision verdicts.

## Task 2: Next precision causal design

**Files:** `experiments/stability-261119/precision-design-audit.md`; reuse original design section4 and current archived graphs/source.

- [ ] Read-only audit of KF/ordinary support provenance, temporal reuse and weight/measurement semantics; bounded streaming counts only during full runs.
- [ ] Rank new falsifiable hypotheses; do not repeat rejected initial-domain/prune/ordering interventions or tune noise/loss from ATE.
- [ ] Define a frozen representative subgraph selected without GT, including exact boundary/point treatment, baseline equivalence gate, cost/memory budget and independent held-out evidence.
- [ ] Implement an isolated H1 A/KF vs B/sparse-ordinary diagnostic in `experiments/stability-261119/subgraph_probe.cpp.txt` and `run_subgraph.py`; no production changes. Three pre-registered 800-point windows share KF/point/gauge, original pixel/noise/Huber and30x2/prune; B adds free ordinary nuisance poses without an online-pose prior. Evaluate held-out ordinary by fitting on a pre-registered half of original stereo points and scoring the other half. Keep all failures. GT is never a solver input or selection criterion.
- [ ] Run this probe only after timed trials finish: maxiter0 preflight, then at most20s per window pair in a fresh output directory. A timeout stops the probe without window replacement. Strong fixed short-window boundaries cannot establish or falsify the full global3cm failure; report scope honestly.
- [ ] Root checks design against evidence before any new solver/product change. A successful runtime result alone does not satisfy the original combined acceptance.

## Task 3: Record and next stage

- [ ] Update task_plan/findings/progress and retained acceptance report; local checkpoint, no push.
- [ ] Keep M2-B unimplemented until the preceding stated acceptance/design work is resolved. M2-B needs its own concrete lifecycle design and tests, not a direct weak-depth cutoff.

## Execution update: runtime failure takes priority

Round3 MH completed, raw failed at1203 (real tracking/relocalization failure); append campaign stopped, rounds4/5 not attempted. H1 prototype is static-only and paused. Diagnose exact stage inputs via isolated linker wrappers around unchanged runtime main/library; capture window1188..1205 in memory, dump after exit. Validate ABI/outputs on synthetic12-frame runtime, then at most3 uniquely recorded real prefix capture attempts, no threshold or product changes. A scene RED must precede any root-cause repair. Any product repair requires a new frozen five-run series; historical successes cannot be spliced across binaries.

## 新故障窄范围修复：raw normalized PnP 初值

授权沿用用户“开始执行”及已采用的稳定性标准。这是现有稳定性排查范围内的修复，具体机制由主Agent根据真实RED选择，不声称用户指定过该算法。

真实1201输入22点，三次原样重放失败；prior实际支持1，EPNP声明19但bound factory支持14，best<15在首次Ceres前退出。无初值ITERATIVE全22对应实际支持20（三次一致）。factory判定采用原weight、左右白化及卡方门限，不是2.5像素。

备选比较：降低15门限不符合验收；提前安装取消晋升的seed涉及地图职责/生命周期且不直接修复固定pose RED；在原先验/EPNP都不足时一次ITERATIVE候选最小且可验证。选择后者，仅作为待验证候选。

- [x] 真实夹具转为本地可移植22点archive及相机canonical record；核对原pose/坐标/weight/顺序/XYZ，测试不依赖外部数据。
- [x] 新增raw PnP一致性测试与CMake格式/测试注册；生产Track原样RED，不以诊断副本替代。
- [x] stereo_model_tracking.cpp仅在best<15时一次normalized ITERATIVE no-guess，检查有限/刚性、原factory实际>=15再采用；原两轮Ceres、15门限和原正常路径保持。
- [x] 原case及排列、无效prior、正常路径、14点和退化失败的原子性回归；format→format-check→build→相关测试。
- [x] 独立审查及单次真实鱼眼1927帧pilot验证。
- [ ] 冻结新二进制从第1轮完成连续5次验收，不能拼接旧成功。

预计产品1文件约30行，测试1文件及小夹具/几何record，CMake注册，诊断报告；不调整噪声/weight、不启用新地图策略。若完整精化仍失败，返回诊断，不叠加其它策略。

局部修复及一次完整raw pilot已通过，207回归/260受控执行通过；新冻结fresh5正在运行，第1轮通过，第2轮进行中。整体任务未完成，M2-B继续等待稳定性与精度收尾。

2026-11-20补充：两项冻结全图精度诊断完成，对照3.07625cm，新增860ordinary为3.21464cm，第一pass90/第二30为3.40174cm；两项完整无跟踪失败但精度更差，均拒绝生产合入。最终共同测量成本下降并未提高ATE，不能继续以增加观测或预算作为未验证修复。报告experiments/stability-261120/{full-support-result,first-pass-budget-result}.md。生产仍356f0c8，五轮runtime通过但MH第五轮final3.25642cm，联合验收未完成；M2-B仍未启动。
