# Global Stereo Loop Closure Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 增加独立于当前估计位置的全局双目回环、原子地图纠正及在线可视化，保留可复现的旧功能。

**Architecture:** 固定ORB词典的FBoW适配器和项目倒排索引产生候选；原始双目测量给出独立公制相对姿态。新路径暂存图、地图、别名和缓存后统一提交，值类型事件驱动既有GUI。

**Tech Stack:** C++17、OpenCV、Eigen、Ceres、可选FBoW 0.0.1、Qt5、CMake/CTest。

**Spec:** `docs/superpowers/specs/2026-10-21-global-stereo-loop-design.md`（用户2026-10-21已批准）。

**模型与执行方式：** GPT-6.1 Sol设计计划、数学与关键审核；implementer GPT-6 Luna实施代码、编译、局部调试和实验。保持用户已选的多Agent方式；明确所有权、不得回退其他人的修改。此计划按任务顺序实施，暂不并行编辑共享构建文件。

## Global Constraints

- C++17；遵循Google/.clang-format；新增每个功能cpp不得超过500行。
- 真值只供离线评价；不改变评价器、数据、标定、对齐或轨迹完整性标准；无运行时间上限。
- 新功能默认关闭；旧CLI行为和已验证最佳配置保持可复现；不改前端/局部BA残差或图权重。
- 双目尺度固定，仅SE(3)；独立验证不使用当前世界位姿、位置邻近门限或旧预测LK门限。
- 候选历史间隔至少10s、前10个、序号邻域3、连续3次一致、成功后10关键帧提交间隔；完整几何门限见批准spec。
- 先format、format-check，再编译和相关测试；阶段完成全部回归。CTest3.16使用`cmake -E chdir build ctest --output-on-failure`。
- 不覆盖ROOT用户改动、不修改上一批冻结协议、不推main；Git写操作按沙箱规则处理，不能绕开权限。
- 维护本任务task_plan/findings/progress，保留全部实验结果。精度未达标明确报告；新特性验证不是旧10因素实验的续轮。

## Review Focus

1. 不存在/损坏/类型不兼容词典：读取序列前清楚失败，不能静默落回局部检索（Task1/5）。
2. 检测器耗用全局OpenCV RNG或修改共享Mat：诊断模式不得改变原跟踪结果（Task2/3/5）。
3. 合法几何但无可融合地图点：仍能接受图约束；别名不能重复计内点（Task3/4）。
4. 求解取消、准备分配或缓存索引失败：不得部分更新估计器，允许失败对重试（Task4）。
5. GUI重启与图纠正后旧边端点：generation隔离，按帧ID解析当前轨迹，不出现悬空边（Task6）。

## File Structure / Ownership

以下路径的算法/GUI文件均相对`src/extras/vslam_keyframe_localization/`；测试相对`tests/`。接口在namespace `keyframe`。实施者可在这些职责内新增私有辅助函数，跨任务接口变动须主Agent审核并同步本文。

|任务|新增文件|修改文件及责任|
|---|---|---|
|1|`loop_bow.h/.cpp`, `loop_place_index.h/.cpp`, `keyframe_place_index_test.cpp`|`cmake/Extras.cmake`可选依赖与源；根CMake格式列表；tests/CMakeLists测试注册|
|2|`loop_features.h/.cpp`, `global_loop_detector.h/.cpp`|Task1测试扩充提取、时间一致性与RNG|
|3|`stereo_loop_geometry.h/.cpp`, `keyframe_global_geometry_test.cpp`|仅消费features，不改旧matcher/optimizer残差|
|4|`stereo_loop_transaction.h/.cpp`, `keyframe_loop_transaction_test.cpp`|`stereo_loop_graph.h/.cpp`暂存图接口；`stereo_map_fusion.h/.cpp`canonical/swap；`euroc.h`/`stereo_relocalization.cpp`缓存暂存接口；`stereo_pose_graph.h/.cpp`实际进度回调|
|5|`global_loop_pipeline.h/.cpp`, `loop_event.h`, `keyframe_global_loop_test.cpp`|`euroc.h`, `euroc_cli.cpp`, `euroc_pipeline.cpp`, `runtime_data.h`配置/事件/互斥分支；输出阶段快照|
|6|`runtime_loop_data.cpp`（若recorder增长需拆分）|`runtime_data.h/.cpp`, `runtime_controller.cpp`, `runtime_views.h`, `runtime_trajectory_view.cpp`, `runtime_window.cpp`, runtime模型/集成测试|
|7|本任务目录下新benchmark驱动/清单与报告，文档说明|`docs/programs/extras/keyframe_loop_pose_graph_runtime.md`；不改既有评价脚本|

主Agent在文件拆分后评估：原20–30文件/1500–2500行偏低，当前预算约40–50个文件（含新头文件、测试和构建注册）/2500–3500行；增加主要来自500行上限、独立测试及事务隔离，未扩大功能范围。Task0核对实际预算，不能删必要测试凑数。单独拆分符合500行规则，非无关重构。

### Task 0: 隔离、依赖预检与冻结基线

**Files:** `experiments/global-loop-261021/{task_plan,findings,progress}.md`, 新`implementation_manifest.json`；不改旧冻结文件。

**Interfaces:** 消费批准spec和本计划；产出独立工作树位置、源码差异清单、词典/库兼容报告、固定控制命令。

- [ ] 按using-git-worktrees检查现存隔离环境，从已接受8027ebccd553c0702f8b6a7366f5add0b6b05204建立本任务隔离树；比较ROOT相关文件确认用户新增改动，不能用旧快照覆盖它们。若Git需升级权限，用审批工具执行。
- [ ] 固定工作树编译器/CMake选项和数据输入；读取旧已确认benchmark驱动提取命令，写入本任务manifest，不调用或修改旧队列脚本。
- [ ] 保存初始源码/评价器/数据清单和控制二进制hash；选择未见独立序列只做历史记录和图像完整性检查，冻结后不得按精度换序列。
- [ ] 核对FBoW/vocab来源许可并执行Task1适配器预检（安装依赖不应必要）。不能确认词典预训练来源时先报告阻塞，不在测试集训练替代。
- [ ] 记录实际文件预算；主Agent审核隔离差异、依赖报告和实验协议后放行Task1–6编码。

### Task 1: 词典适配和与位姿无关的倒排索引

**Interfaces:**
- `using LoopWords = std::map<uint32_t, float>;`
- `class LoopVocabulary`：`explicit LoopVocabulary(const std::filesystem::path&)`; `~LoopVocabulary()`；`LoopWords Transform(const cv::Mat&)`; `static double Score(const LoopWords&, const LoopWords&)`; `static bool Available()`。PImpl隔离FBoW；不允许复制。
- `struct LoopPlace { int frame; int ordinal; int64_t timestamp; double score; };`
- `class LoopPlaceIndex`：`void Insert(int frame, int ordinal, int64_t timestamp, const LoopWords&)`; `std::vector<LoopPlace> Query(const LoopWords&, int64_t timestamp, size_t limit=10) const`; `void Clear()`。不接收CameraPose，分数等于FBoW原生score。

- [ ] 写`MissingVocabularyFails/DescriptorTypeRejected/StableTopTen/RecentExcluded/QueryBeforeInsert/ClearIndex`测试；断言10s边界、同分按frame排序、空向量无候选、重复frame拒绝。
- [ ] 配置并运行新测试，确认因接口尚未实现失败，保存原因。
- [ ] 实现FBoW optional发现、私有依赖和无库错误分支；验证`isValid`、CV_8U/32字节；拒绝损坏/非有限词权重。倒排表仅扫描共享词候选，再调用原生score。注册全部新增源/头格式列表。
- [ ] 运行format、format-check、build，再`cmake -E chdir build ctest -R extra_place_index --output-on-failure`。另用独立build目录`-DCMAKE_DISABLE_FIND_PACKAGE_fbow=TRUE`验证原功能构建及Available=false。
- [ ] 主Agent检查实际FBoW score一致性和错误路径，通过后仅提交本任务文件快照；不stage整个dirty ROOT。

### Task 2: ORB测量缓存与候选一致性

**Interfaces:**
- `LoopFeatures`包含`frame/ordinal/timestamp/image_size`、`cv::Mat descriptors`、对应`std::vector<cv::KeyPoint> keypoints`、`std::vector<Observation> observations`、`std::vector<Vector3> camera_points`、`std::vector<unsigned char> depth_valid`；所有数组逐行对齐，Mat独立持有。
- `LoopFeatures ExtractLoopFeatures(const Camera&, const StereoImages&, const StereoFrame&, int ordinal)`：2000 ORB，调用独立StereoFrontend.MatchStereo并按正视差三角化；2px内最近frame observation关联可选地图ID，平局按ID且一对一，未关联ID=-1。
- `class GlobalLoopDetector`拥有vocab/index/缓存/一致性链：构造`(const Camera&, const std::filesystem::path&)`，`std::vector<LoopPlace> QueryAndRemember(const StereoImages&, const StereoFrame&, int ordinal)`，`const LoopFeatures& Features(int frame) const`，`void Clear()`，`void Accepted(int ordinal)`。查询先于插入，Accepted管理10KF冷却。

- [ ] 写`ThreeQueriesConfirm/GroupIntersection/RestartClears/CooldownTen/ExtractionOwnsPixels/RngRestoredOnFailure`测试；断言第1/2次不输出、第3次输出，候选不受虚构>2m位姿影响，10KF间隔边界明确。
- [ ] 运行测试确认失败，再实现私有RAII保存/恢复`cv::theRNG().state`，按frame/候选ID的固定种子派生；所有失败/取消出口恢复。禁止cv::setNumThreads和共享Mat原地修改。
- [ ] 按spec分组/一致性/排序实现；所有权和缓存内存有界于关键帧测量数量，不缓存整套原始序列图像。
- [ ] format/check/build和Task1/2测试通过后主Agent检查检索无位姿输入、ORB左右测量实际有效，保存快照。

### Task 3: 独立双目相对几何

**Interfaces:**
- `struct LoopPointPair { int reference_feature; int current_feature; int reference_point; int current_point; };`
- `struct LoopGeometryResult { int reference=-1; int current=-1; bool accepted=false; CameraPose current_from_reference; int matches=0; int inliers=0; std::string reason; std::vector<LoopPointPair> pairs; };`
- `LoopGeometryResult VerifyStereoLoop(const Camera&, const LoopFeatures& reference, const LoopFeatures& current, const StereoMapFusion&, const std::function<void()>& checkpoint={})`。不接收估计位姿/世界点位置，融合仅只读Representative用于去重。

- [ ] 写`NonCommutingRelativePose/DriftIndependent/RepeatedDescriptorsRejected/InvalidStereoRejected/CanonicalDuplicatesNotCounted/HalfOfAllMatchesRequired/SpatialCoverage`测试。合成至少80个覆盖网格的双目点，注入非共轴旋转和离群匹配；断言reference→current方向及50%分母包含无深度匹配。
- [ ] 确认失败后实现双向ratio/距离/唯一匹配和双向PnP，无初始猜测；使用固定原参数200/1.5px/.999。
- [ ] 在独立Ceres相对姿态问题中用四视图双向重投影细化固定尺度变换，使用现有Huber机制；加入spec全部40/50%/6格/.3/.25/2.5px/.8px/.06m/.015rad门限。checkpoint及RNG隔离覆盖正反PnP与细化；不改原Track函数。
- [ ] format/check/build、几何和既有loop测试通过。主Agent审核四视图残差方向、正深度、地图别名计数与变换取逆后保存快照。

### Task 4: 图、地图、别名和缓存事务

**Interfaces:**
- `StereoMapFusion::Representative(int) const`只读；`Swap(StereoMapFusion&) noexcept`。
- `Relocalizer::PreparePoses(const std::vector<StereoFrame>&) const -> std::vector<CameraPose>`校验全部entry；`CommitPoses(std::vector<CameraPose>&) noexcept`只交换逐entry姿态（数量由Prepare保证），描述子/ID不改。
- `StereoLoopGraph::PrepareRelativeLoop(int reference,int current,const CameraPose& current_from_reference,const std::vector<StereoFrame>&,const std::function<void()>& checkpoint={}) const -> PreparedLoopGraph`；结果含usable、临时完整图状态和校正姿态；`Commit(PreparedLoopGraph&) noexcept`不碰日志；旧CloseLoop保持行为。
- `PreparedLoopTransaction PrepareLoopTransaction(int current, const LoopGeometryResult&, const std::vector<StereoFrame>&, const std::vector<Landmark>&, const StereoMapFusion&, const StereoLoopGraph&, const Relocalizer&, const std::function<void()>& checkpoint={})`；结果拥有usable、临时frames/points/fusion、PreparedLoopGraph和prepared_cache_poses；临时副本中纠正帧点、融合合法配对、同步并准备缓存。`CommitLoopTransaction(PreparedLoopTransaction&, std::vector<StereoFrame>&, std::vector<Landmark>&, StereoMapFusion&, StereoLoopGraph&, Relocalizer&) noexcept`最终交换。
- 求解进度在`OptimizeStereoPoseGraph`现有参数后追加默认空`std::function<void(int,int)> progress`；旧调用编译行为不变。

- [ ] 写`RejectedSolveLeavesAllState/CancelBeforeCommit/BadCacheIndex/ZeroMergesAcceptsEdge/SuccessfulAtomicCorrection/FailedPairRetry/FixedOdometryEdges`；用既有peer方式检查私有状态，不加入生产测试故障开关。用checkpoint抛出模拟取消，坏缓存索引模拟准备失败。
- [ ] 先看到失败，再实现准备容器：求解、ApplyStereoPoseGraphCorrection在临时帧点上运行、融合并canonicalize、缓存准备、所有分配完成后才commit。准备失败不触及accepted pair/图边/别名/估计器。
- [ ] Ceres真实迭代回调报告并检查取消；权重/首节点固定与旧一致。I/O和GUI回调在提交之后，回调出错也不得把已提交状态记录成rejected；日志I/O失败标记运行失败并保留提交状态诊断。
- [ ] format/check/build，运行新事务及既有pose_graph/loop_pose_graph测试。主Agent审核所有潜在抛异常点在commit之前，noexcept正文不得分配、求解、写日志；保存快照。

### Task 5: CLI与管线互斥接入、分阶段轨迹证据

**Interfaces:**
- StereoConfig增加`bool global_loop_closure=false, loop_detect_only=false; std::filesystem::path loop_vocabulary;`。
- `LoopEvent`含reference/current、阶段/拒绝原因、score/matches/inliers、accepted、纠正m/rad、迭代/总数；`PipelineHooks::loop = std::function<void(const LoopEvent&)>`。
- `class GlobalLoopPipeline`构造`(const Camera&, const StereoConfig&, const std::filesystem::path& output, const Matrix3& rectification=Matrix3::Identity())`，`Process(const StereoImages&, std::vector<StereoFrame>&, std::vector<Landmark>&, const std::vector<int>&, Relocalizer&, const PipelineHooks&, const StereoMapFusion* diagnostic_aliases=nullptr)`；内部拥有detector/fusion/graph。`Canonicalize`/`Synchronize`替代新路径对旧loops调用，不同时运行两者。

- [ ] 写`GlobalAndDetectConflict/RefineConflict/BaselineResets/MissingVocabularyBeforeReader/DisabledConstructsNothing/DetectOnlyPreservesState`测试；CLI参数顺序采用原测试风格，词典错误优先于缺数据错误。
- [ ] 实现预检、模式规范化和Help；Process只在关键帧调用；OFF不构造新对象，detect-only只提取查询/验证/日志，不RememberKeyframe到活动估计器图、不融合。默认参数不改。
- [ ] 成功prepare之后、commit之前保存当前前缀轨迹快照；commit之后保存同前缀快照及loop event，命名`loops/<current>/{before_graph,after_graph}.{csv,tum}`。沿用原WriteTrajectory坐标转换，抽到职责单一的输出模块若pipeline增长；路径写失败不能称已接受/成功运行。最终保留原`progress.*`和`trajectory.*`分别为最终BA前/后；不能把在线未纠正历史拼成“全程无闭环控制”。
- [ ] 保存JSON/CSV模式、候选、拒绝原因、几何/图统计与vocab版本/hash；accepted行只在commit后。零合并回环仍可accepted。
- [ ] format/check/build和新集成测试通过；固定80帧OFF/detect-only比较trajectory、frame计数与RNG，实际图像重访片段检查ORB/vocab/几何端到端证据，不用假BoW替代库集成。主Agent审核后保存快照。

### Task 6: GUI回环事件与边

**Interfaces:** RuntimeSnapshot增加`std::vector<std::pair<int,int>> loop_edges; LoopEvent latest_loop; int accepted_loops=0;`。`RuntimeRecorder::Loop(const LoopEvent&)`保存事件；Stage不增加accepted。Controller在工作线程连接hook并使用既有generation发布；不直接操作Widget。

- [ ] 扩充runtime_model测试：rejected不加边、accepted唯一计数、restart清空、帧ID缺失不绘制、纠正轨迹后边端点更新；运行确认失败。
- [ ] 实现Recorder/controller值快照；处理事件期间保留现有阶段与暂停/取消逻辑。将accepted边复选框加入轨迹控件；按当前显示轨迹的frameID映射求端点，显示前/后轨迹时使用对应位置。
- [ ] 右侧简短“回环/内点/纠正/状态”，保留现有曲线、底部按钮和上下匹配布局；不用特征历史长连线展示闭环。真实iteration/total进度取Task4回调。
- [ ] format/check/build，offscreen runtime_model/integration及现有controls/evaluation测试。GUI真实桌面交互若需启动权限走标准审批；保存截图和暂停/重启证据。主Agent审核线程/generation后保存快照。

### Task 7: 完整回归、双集同binary对照与独立验证

**Files:** 本任务新`protocol.json`、独立驱动、`results.json/results.md`和三文件进度；在线命令文档。

**Interfaces:** 消费唯一冻结的候选binary、vocab和不可变评价器；输出可复查原始日志/轨迹/阶段指标及接受决定。

- [ ] 主Agent先做关键代码审核，实施者修复必须重新跑受影响测试。执行`cmake --build build --target format`、`cmake --build build --target format-check`、`cmake --build build -j2`、`cmake -E chdir build ctest --output-on-failure`；实际测试数量必须不低于原112加新增项，无空测试通过。
- [ ] 以同一binary依序跑MH01旧最佳control、detect-only、global及KITTI00对应三模式；控制保留`--loop-closure --global-iterations 100 --stereo-cycle`，global只切换到新互斥模式并加词典，不改变features1200/window10/local8。detect-only保留控制旧loop路径，新增检测器只旁路（新global路径与旧loop互斥）。具体完整命令从Task0冻结清单引用，禁止临时手输不同参数。
- [ ] 校验OFF/control与detect-only一致性；核验MH3682/3555与KI4541/4540、首尾时间和run completed。若不一致先报原因，不在部分轨迹上宣称达标。
- [ ] 用原评价器评价完整progress/trajectory、每条已提交闭环同前缀before/after；每对使用同GT窗口和相同评价器配置，不把前缀ATE与完整ATE直接排名。比较完整global/control的1m平移RPE及ATE、旋转；列出finalBA是否改善自身progress。
- [ ] 冻结独立序列控制/全局各跑一次，失败也记录；不按结果重新选择。没有可用未见序列时明确未完成独立验证。
- [ ] 主Agent决定功能与精度两个结论。双集不退化、完整性和测试均过才推荐新配置；退化保留默认关闭的功能与失败证据，不覆盖旧最佳。尚未达到0.5%不得写“达标”。需要下一批精度试验时再用Autoresearch，单因素最多10轮且连续3轮无效停止。
- [ ] 更新文档运行方式、词典预检、三阶段指标、失败与下一步；最终仅同步经审查任务差异到ROOT并重跑必要格式/构建/测试验证，不从隔离树整目录覆盖用户文件；不自动push。

## Self-review

已逐节核对spec：独立检索Task1/2，双目门限/方向Task3，原子提交和零融合Task4，CLI/随机隔离/阶段证据Task5，可视化Task6，完整性/双集/独立序列Task7。共享接口保持一致；`LoopEvent`定义在算法头，RuntimeSnapshot只引用；新模式与旧模式互斥，detect-only旁路控制路径。预算变更评估、词典来源核查和无未见序列分支都有明确负责人，不以假兼容或部分指标通过收尾。

实施接口澄清：Task5在stereo_loop.h增加HistoricalMapClosure::fusion() const只读getter，用于诊断叠加旧闭环控制时解析其真实别名；GlobalLoopPipeline::Process可选diagnostic_aliases仅用于读取，global模式仍只用自己的融合状态。原AGENTS的500行限制约束生产功能类cpp；当前567行纯测试函数TU经主Agent评估保留，生产几何文件486/173行。

Task5输出澄清：构造器接收reader.rectification()，共享trajectory_output模块保留既有物理cam0四元数与时间/精度格式；Camera不包含此旋转，不能默认输出rectified坐标并当作物理cam0。以非单位rectification测试约束输出语义。
