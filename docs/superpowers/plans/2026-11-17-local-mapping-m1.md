# Local Mapping M1 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [x]`) syntax for tracking.

**Goal:** 正式局部地图持续维护双向观测关系，并移除已经被 seeds/owner/snapshot 取代的兼容入口。

**Architecture:** 复用 ObservationOverlay 和不可变记录；抽出可独立准备/安装的 observation batch，与既有 paired transaction 共用索引更新机制。LocalMappingBackend 在所有写入路径维护索引，保留 frame.observations 为现有算法输入。几何、噪声、因子、KF/BA 策略和线程归属本批不变。

**Tech Stack:** C++17、现有 CMake/Ceres/OpenCV、ObservationOverlay/ObservationReadView。

**Spec:** `docs/superpowers/specs/2026-11-17-local-mapping-section4-design.md`，M1。

## Global Constraints

- 针孔使用矫正图像；鱼眼使用原始图像与实际左右二维像素；不新增模型特判后端分支。
- 稳定 formal IDs，不因索引维护而重排观测、增删约束或更换参数。
- 新增/替换先准备资源，append 安装不抛异常；任意 legacy 或已经写入的 BA 更新若失败须 fence，不能继续读取不一致地图。
- 不在每帧 Freeze/拷贝全图索引；append 仅新帧，BA 仅受影响帧；legacy 历史任意写入的原有全图校验成本单列。
- 功能 cpp ≤500 行；新增文件同步更新 CMake 的源码/格式清单。
- 每次代码修改后 format→format-check→build→相关测试。CTest 3.16 使用 `cmake -E chdir build ctest`。
- 用户已授权执行；现有隔离 worktree `huminghao/vslam`，不创建额外 worktree，不推送。实施 Agent 不提交，主 Agent 在检查通过后统一管理提交。

## Review Focus

- 同帧同点多条 observation：保留测量顺序和数量，反向 frame membership 只计一次（Task 1/2）。
- 多帧同时增删共享点：最终 posting 合并不能覆盖彼此（Task 1）。
- 最后一个替换非法、token stale 或取消：无部分索引安装，旧不可变 range 继续可读（Task 1/2）。
- legacy/fusion 更改历史 point ID 或新增实际像素观测：raw 索引必须同步，不能只看最新帧（Task 2）。
- BA 仅改 pose、stale BA、不进入局部优化的普通帧：不能误更新索引或漏记普通帧（Task 2）。

---

### Task 1: 可准备的 observation batch，共用 staged 索引维护

**Files:** observation_store.h / observation_store_internal.h / observation_overlay.cpp；新增 observation batch cpp/header（如需）；prepared_map_write_observations.cpp / prepared_map_write_internal.h；tests/keyframe_observation_store_test.cpp 和 prepared-map-write 相关测试；必要的 CMake 清单。

**Interfaces:**
- Consumes: ObservationOverlay、FrozenObservationFrame、ObservationReadView。
- Produces: `PreparedObservationWrite(ObservationOverlay&, std::vector<FrozenObservationFrame>)`，`void Validate() const`，`void Commit()`。同一 owner 线程、捕获 generation、一次提交，检查后安装不分配/回调。实现可放 observation_store.h 的 pimpl 声明。
- 保持 PutFrame、PreparedMapWrite 现有行为及 lease 精确保活语义；不得复制第二套 posting 更新算法。可抽共享内部 stage/install implementation。

- [x] 先添加多帧共享 posting、重复 frame ID、末项非法、stale generation、重复提交、丢弃 prepare、旧 range lifetime 的行为测试，运行确认新功能缺失。
- [x] 实现 batch stage/install；保留现有 metadata/session/revision 验证，按受影响点合并 memberships，预分配节点后 install。
- [x] PutFrame/paired map write 复用实现；移除被替代的重复算法，保持 paired retirement/failed prepare 测试语义。
- [x] format、format-check，构建相关目标；运行 observation store / prepared map write / failure / lifetime 测试。
- [x] 自审并向主 Agent 报告 RED/GREEN 命令、变更、边界，不自行提交。

### Task 2: owner 双向关系生产接线

**Files:** local_mapping_backend.h/.cpp、local_mapping_lifecycle.cpp、local_mapping_feedback.cpp；新增 local_mapping_observations.cpp（控制类文件长度）；tests/keyframe_local_mapping_observations_test.cpp；pipeline 诊断/测试及 CMake 清单。

**Interfaces:**
- Consumes: Task 1 PreparedObservationWrite、ObservationOverlay、ObservationReadView。
- Produces: owner `ObservationRange Observations(int frame) const`、`std::vector<int> Observers(int point) const`、`size_t KeyframeSupport(int point) const`，都 CheckAvailable，不发布 mutable overlay；数值参数验证，合法但未使用点返回空集合。
- 只读统计 `ObservationIndexStatistics`：stored_frames、posting_entries、last_updated_frames、last_updated_observations、total_updated_frames；用于断言 append/BA 无热路径全图重建，不将 stats 当成算法输入。

- [x] 先写两模型 KF/ordinary append、重复观测、版本拒绝/取消、Import 的对照测试，确认 owner 当前缺少索引接线。
- [x] owner 持有 overlay 和空 immutable root；stamp/validate 后准备新帧索引，reserve formal 容器，先完成 batch 可检查提交，再执行不抛 append；Import 一次准备全量后安装。metadata 使用 session 与单调本地 revision/sequence，旧观测内容不因纯位姿更改而重盖。
- [x] legacy writer 在既有 changed=true 校验循环中比较 indexed 与实际观测（包括 binding identity、weight、实际左右像素），只准备实际变更帧；BA 对 merged_frame_ids 同样比较并同步。错误发生后 fence，与现有更新语义一致，不声称 rollback。纯位姿变化不替换观测记录；false callback 保留现有“没有任何修改”的调用契约和快速路径，不为部分检测违约者而每帧扫描全部历史。
- [x] 添加历史补观测/替换 raw ID、alias canonicalization、BA 异常观测实际剔除/未选观测保留、stale BA、pose-only 不替换、旧 range/借用 view 生命周期、跨线程/重入拒绝测试。
- [x] 在真实 ProcessEuroc 测试路径检查索引一致性，避免只有构造器测试接线；可加入 owner 自检供测试 hooks 使用，禁止默认每帧全图遍历。
- [x] 生产集成采用最终 owner writer 返回后导出 `observation_index.json` 的只读统计，避免在 legacy 写回调内部重入 owner；真实 pipeline 测试将 stored_frames/posting_entries 与 finished hook 捕获的唯一 frame→point 边数对照。额外查询负担不进入默认每帧流程。统计不能代替 owner 内容一致性单测。
- [x] format、format-check、build，运行 owner / feedback / scheduler / snapshot / pipeline 相关测试。
- [x] 独立审阅 spec/质量；修复后报告，主 Agent 更新 ledger。

### Task 3: 删除已替代入口并保持算法覆盖

**Files:** stereo_keyframe.h/.cpp、euroc.h、stereo_frontend.cpp、raw_stereo_frontend.h/.cpp、frame_tracker.h/.cpp、euroc_pipeline_updates.h/.cpp 及调用方；原有 frontend/keyframe/frame_tracker/local_map/snapshot 测试，可使用共享测试 fixture。

**Interfaces:**
- Consumes: PrepareSeeds、KeyframePolicy、owner promotion、真实 LocalMapSnapshot。
- Produces: 唯一 seeds→owner 的正式点分配入口；唯一 snapshot 的 tracker 输入。

- [x] 迁移旧测试到 seeds 或正式 owner；保留 CountNear/ShouldInsert 的边界、seed geometry、promotion ID/世界坐标、失败不部分安装、track source token 和有效 snapshot 覆盖。
- [x] 删除 TryInsert、StereoFrontend::Add、RawStereoFrontend::Add、TrackingMapView 与 tracker 旧 Process overload。删除 CaptureTrackingSnapshot 的无用 factory 参数并修改所有调用。
- [x] `rg` 确认上述旧符号无残留定义/调用；只保留有意义测试，无运行兼容开关。不得删除 BuildLocalMapSnapshot 的外部验证或真实可选功能。
- [x] format、format-check、完整构建；运行全部非数据集回归。
- [x] 主 Agent 独立串行运行 MH_01 和原始鱼眼全序列，记录功能、轨迹口径和时延；MH_01 用同配置基线，raw 无 GT 不报 ATE。再运行已注册 dataset tests。
- [x] 更新 findings/progress/设计矩阵，报告 M1 完成及 M2–M5 尚未实施；全分支审阅与必要修复后交付，不自动 push。

## Self-review / execution ruling

M1 覆盖 spec 的 7 条索引不变量与已替代入口清理，不代替 M2–M5。Task 1 提供唯一 Prepare 接口给 Task 2；Task 3 仅删除旧入口、消费已有接口，需在 Task 2 完成后跑最终完整回归。各任务顺序执行，避免共享构建和 CMake 并行写冲突。用户“开始执行”及仓库 implementer 委派规则已明确执行方式，无需再次询问计划确认。
