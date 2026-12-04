# 第 4 节局部估计与建图落地设计

状态：独立 builder 检查已通过；用户于 2026-11-17 回复“开始执行”，确认推荐路线及保守删除范围。先实施 M1，其他阶段按本方案逐步细化。

实施更新：M1 已落地并通过 format/check、完整构建、190/190 测试及 MH_01/raw GUI 全序列。验收见 experiments/local-mapping-section4-261117/m1-acceptance.md。M2 已落地；M3 的共享邻域、跨关键帧建点/补关联/局部融合及 model-aware multiview 已完成 MH_01/raw 全序列功能验证。全序列初测发现 M3 维护与局部 BA 的顺序冲突导致 BA 结果被 stale 丢弃；修复后 MH no-global final ATE：control 2.180、creation 2.156、association 2.244、model 三次 2.024–2.233、maintenance 2.271、all 1.952–2.593 cm。生产全局 BA 仍有退化：control 2.681、model 3.309、all 3.644 cm，故开关保持默认关闭。证据：experiments/m3-full-validation-261122/ 和 experiments/m3-order-fix-261123/；计划见 docs/superpowers/plans/2026-11-22-m3-*.md。M4 已实施为 dedicated `LocalMappingWorker` 串行事务架构：单一地图 owner、值消息、不可变 snapshot、旧 snapshot commit 契约、帧边界 BA 串行（stale 0）、typed cancellation。验收见 docs/experiments/2026-11-23-m4-local-worker-acceptance.md。完全异步流水线、loop/pose-graph 值消息和 M5 仍未实施。

Builder 检查结论（2026-11-17）：不存在阻止 M1 制定实施计划的重要问题。当前单帧 ObservationOverlay staging 与 PreparedMapWrite 的多帧 posting 合并可作为实现依据；抽出 owner 可用的 prepare/commit 属于实施选择。审阅没有运行编译或测试。

基线：`7ab8468`；目标原文 `/home/huminghao/Downloads/VSLAM前后端分离工程设计方案.md` 第 4 节。事实矩阵见 `experiments/local-mapping-section4-261117/findings.md`，两个 audit 报告提供源码与测试行号。

## 意图与约束

补齐局部建图的生产闭环，而非只增加接口名称：关键帧接纳→观测关系→建图邻域→建点与验证→补关联/融合→局部 BA→维护→发布。

用户明确功能完成优先，不以严格耗时/精度指标阻断功能工作；仍须记录轨迹和卡顿变化、运行回归，不以 GT 参与估计。针孔继续使用自己的矫正图像，鱼眼使用原始图像与真实左右二维像素；后端依赖统一 geometry/factor 接口。C++17、现有 Ceres/OpenCV，功能 cpp ≤500 行。

不能混淆出 BA 窗口、出 tracking cache、从长期地图删除。稳定 ID 不因退休而重排。单个异常残差只处理观测，不据此删整点。远点可保留给旋转跟踪，即使暂不适合深度优化。

本次推荐目标采用原文第 4 节的独立局部后端统一执行模型；它覆盖旧 2026-10-24 设计中“局部建图/BA 保留前端线程”的归属。此项必须经用户明确确认，第一批不先迁线程。

## 选型与阶段

一次性迁线程、改地图存储和增删约束会让回归无法归因；仅清理命名又不能解决设计缺口。推荐按依赖顺序分 M1–M5，每批有生产接线和验收记录。当前请求先审计并确认这份完整路线，再执行 M1；M1 完成后明确报告后续尚未完成项。

### M1：正式观测关系与唯一建图入口（本次首批）

**原理**：地图点的支持、共视、融合冲突与剔除都依赖一致的“帧→观测→点”和“点→观察帧”。先固定这一不变量，保持所有几何计算、因子、噪声和 KF/BA 策略不变。

**模块职责**：LocalMappingBackend 仍是唯一正式地图写者。复用既有 ObservationOverlay / ObservationReadView，提供 owner 内部观测关系模块，封装帧的增量替换、raw point 的 observer 查询和 KF 支持查询；不再另建平行索引框架。向调用方提供按值结果或受 owner 生命周期约束的只读范围，不泄漏可跨线程使用的 mutable overlay。

frame.observations 在迁移期仍为算法输入。store 的不可变帧记录是同一 owner 提交维护的索引投影，不允许调用方单独写 store；需在文档中注明这份额外内存，不能宣称唯一物理副本或常量内存。该阶段不在每帧 Freeze 全历史，不扫描全图重建索引，不引入图像副本。

**提交不变量**：

1. 对每个 formal frame，索引 observations 与帧中顺序、point ID、实际测量、binding 一致。
2. RawObservers(p) 等于所有含 p 的正式帧 ID，升序、同帧重复观测只计一次；ordinary frame 和 KF 均纳入，KF 支持统计只算 KF。
3. append 只处理新帧；局部 BA 只替换实际受影响帧；纯 pose/point position 变化不更新观测索引。删除观测后不能遗留反向边。
4. Import 一次性构建；旧 fusion/legacy writer 因任意写权限可能改历史观测，过渡期必须校验/同步所有实际改变帧，不能跳过这类路径，也不能把它伪装成有界热路径。其现有全图校验成本单列，后续由 typed delta 消除。
5. 新增/替换需在安装前准备可抛异常的数据和资源，正式 append 与索引不能一方成功后抛错继续运行。复用/补齐现有 store 的 staged 批量更新能力；不能用整个全图复制获得原子性。legacy 回调异常维持 fence 语义，不谎称回滚。
6. 拒绝、取消、不适用/stale BA 不改变索引；旧 read range 的有效性遵循现有 immutable record/overlay generation 规则，跨更新不得继续查询借用 view。
7. alias 后帧中的 raw IDs 与索引一致；canonical 关系仍按现有回环逻辑提供。M1 不把 raw/canonical 混为同一索引，不更改 fusion 选代表点规则。

实施明确：legacy 回调 `false` 的既有契约是完全没有几何/观测/alias 修改，M1 保留其快速返回。mutable vector 无法在不遍历的情况下识别调用方谎报；不新增每帧历史扫描去部分检测违约写者。索引保证覆盖遵守契约的正式写入，legacy 任意写权限的彻底收敛留待 typed delta 迁移。

**真实消费者**：owner 的只读观测查询即为后续 LandmarkManager 的数据来源，并加入通过生产 ProcessEuroc 的一致性检查/诊断测试。M1 不改当前 BA 邻域算法去强行制造精度变化，不把“索引已维护”描述成“已实现所有点生命周期”。

**清理**（替换测试后直接删除，不新增运行开关）：

- StereoKeyframeInserter::TryInsert：旧试探追加正式点路径。保留 CountNear/ShouldInsert，被正式 KeyframePolicy 使用。
- StereoFrontend::Add 和 raw Add：正式主流程已使用 PrepareSeeds→owner promotion。将相关算法测试改用 seeds 或 owner；保留种子几何与拒绝原子性覆盖，不为旧接口保留生产路径。
- FrameTracker::Process(TrackingMapView)：测试迁移到真正带 token 的 snapshot，生产只留 snapshot 输入。公开 BuildLocalMapSnapshot 的外部输入校验仍保留。
- CaptureTrackingSnapshot 未使用的 factory 参数，若调用清晰可同步删。

**位置与规模估计**：local_mapping_backend.{h,cpp}、local_mapping_lifecycle.cpp、local_mapping_feedback.cpp、必要的 observation store staged 更新文件、euroc_keyframe_mapping/pipeline 调用、stereo/raw frontend、stereo_keyframe、frame_tracker，以及相关测试和 CMakeLists/cmake/Extras.cmake。预计 18–28 文件，净增约 500–1200 行（含测试），旧接口另有删除；精确拆分由实施计划确定，超过功能 cpp 行数上限拆分组合职责。

**验收**：增点/KF/ordinary/import/BA 删除/legacy 补观测及 alias/拒绝与取消/错误注入不变量；raw 与针孔同路径；索引不改变 observation 序列。先 format→format-check→构建→相关测试，再既有非数据集回归；MH_01 与既有鱼眼数据功能回归记录 frame/KF/point/观测统计和轨迹，MH_01 分开报 online 与 final ATE。不新增完整数据集的重复测试定义，复用已有运行入口。索引每次写入帧数/观测数和副本规模应可检查，防止偷偷热路径全图重建。

### M2：LandmarkManager、质量与生命周期

复用 M1 关系管理，增加点的来源、首次/最后 KF、有效 KF 支持与候选/确认/无效/alias 状态；保留稳定位置槽位，以逻辑状态阻止无效点进入 tracking/BA，而非 erase 导致 ID 改变。

统一从实际像素噪声与 camera rig 的 triangulation 几何计算深度/距离不确定性，针孔和鱼眼分别经 model-aware projection/unprojection；raw 使用射线正 range，不能用 z>0 排除后半球合法点。先只记录质量分布和状态建议，不改接纳阈值；之后另一个单因素阶段启用维护。

弱深度与无效状态分开；单次残差不退休整个点，支持减少、质量失败、观测冲突等须记录原因。alias 合并支持集合且去重。没有真实投影检查时不得伪造 found/visible 比率。门限、最小支持与候选寿命在阶段设计中明确定义后实施。

### M3：共享邻域、跨 KF 新点与局部融合

LocalMapSelector 内部提供按时间/共视/有效视角基线的建图邻域，tracking、BA、maintenance 分别消费用途集合，而非强制同一批帧。

现有 frame 只有已建图点，须增加未关联 track/关键帧特征及受限图像或 patch 数据保留，才能做真正跨 KF 新点匹配；不能把 Retriangulate 改名充数。匹配尊重两相机模型，射线三角化后做双侧可见性、视差、重投影及不确定性验证。

补关联和 fusion 必须同批更新观测、raw→canonical alias、点质量，拒绝同帧双点冲突/测量不一致。误融合影响大，先合成几何/冲突测试，后数据集单因素试验。创建、匹配、融合分别有候选数、成功数、扫描预算及游标。新实现覆盖旧 --multiview 功能并验证后再退役该 pinhole-only 分支；不能预先删除有用户功能的开关。

### M4：独立局部后端统一执行

独立 LocalMappingWorker 内构造/独占 LocalMappingBackend、LandmarkManager、LocalMapSelector、LocalOptimizer。同一个状态拥有线程串行推进建图阶段并调用求解；Ceres 内部线程不算第二个地图拥有者。生产局部优化不再另保留 BundleWorker 作为第二套调度器。

前端提交值消息、消费已发布不可变 snapshot/反馈/接纳终态，不跨线程调用 Read/WriteView。允许跳过可选维护批次，不丢已接纳 KF；有界队列满时明确接纳/重试语义，不能把后台结果延迟伪装成最新。ordinary frame 的时序、初始化首批可跟踪点、proposal 基于旧快照的接纳兼容性、global loop 修正的串行应用、取消排空与发布协议必须在 M4 详细设计时写出并确认，不能把当前 SameToken 原样照搬后宣称异步可用。

先保留当前 ordinary pose/from_anchor 与 online/global 输出语义，修正传播若需要改变另做单因素验证。生产 GUI/CLI 使用相同局部后端；测试可在当前线程显式驱动阶段，不为生产保留两套建图代码。结束全局 BA 是离线后处理，仍独立于本局部执行职责。

### M5：冗余状态与长期地图

关键帧退休要检查共视冗余、基线、锚依赖、回环和重定位需求；保留锚/代表性 KF，逻辑退出局部选择与长期删除分别操作。长期加载/淘汰以稳定 ID、描述子/几何可恢复和 archive 版本为契约。先实现逻辑集合与可恢复存储，再物理回收，不把所有历史常驻称作按需加载。

## 保留与最终退役原则

保留 GUI、真值显示、针孔/原始鱼眼两条相机前端、现有全局 BA/回环、VIO、archive 与模拟/ROS 模式。它们不因与本局部阶段不同而删除。

legacy neighborhood 暂作精度基准；新的选择策略未验证前不统一为更大窗口。dense-local、同步 BA 与 --defer-local-ba 的重复编排在 M4 有等价能力且全部支持配置验收后再合并；若不支持某真实功能，需明确退役而非静默忽略配置。

## 验证与交付

每阶段先形成可验证不变量，用有行为意义的测试覆盖，再格式/构建/相关回归；新增源码更新构建和 format 清单。指标实验最多每批 10 轮、连续 3 轮无进展停止，不为提高一个数字牺牲回归。结构变更与参数/约束变化分开，保留失败结果。每阶段报告原文矩阵变化、删除入口、测试证据、指标口径和仍未完成项，不自动推送。

## 待确认决策

1. 是否采用原文第 4 节的独立局部后端作为最终目标，按 M1→M5 渐进迁移，明确覆盖旧方案的局部状态线程归属？推荐采用。
2. 是否按上述保守删除清单执行，先删除已替代入口，有用户功能的可选分支等替代验收后再删？推荐采用。

确认路线后先实施 M1；后续 M2–M5 不是一次性无界修改授权，各阶段须先补齐自身具体策略与验收再实施。
