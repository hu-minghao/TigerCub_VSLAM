# Feature Balance and Online Speed Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 实现可验证的定位补点均衡，并以独立OpenCV线程实验降低在线延迟，保持完整数据精度。

**Architecture:** 在保留legacy Add的同时增加8×6负载均衡选择器；独立profile模块采集互斥阶段和真实定位分布。用进程级OpenCV线程租约管理headless/GUI生命周期，地图和帧状态写入仍串行。

**Tech Stack:** C++17、既有OpenCV/Ceres/Eigen/Qt5、CMake/CTest、现有Python评价器。无新依赖。

**Spec:** docs/superpowers/specs/2026-10-23-feature-balance-speed-design.md（用户已确认完整设计）

## Global Constraints

- 规划/实验选择/关键审核：主Agent GPT-6.1 Sol；C++实施/编译/实验：implementer GPT-6 Luna。
- 工作源码 `/tmp/vslam_frontend_261023`，来自当前ROOT工作内容而非git HEAD；ROOT实验记录 `experiments/frontend-balance-speed-261023`。
- 不写Git元数据、不提交/推送；快照/哈希/差异代替提交review package。不得删除独立副本或记录，直到已交付且证据持久化。
- 不修改旧实验/评价器/数据/真值/标定；data为只读输入链接，docs/web已拷贝为隔离实体（仅格式工具可处理，不做任务外编辑）；不覆盖ROOT已有改动。
- 全部生产功能cpp≤500行；新增文件加入CMake构建及PROJECT_SOURCES/PROJECT_FORMAT_FILES。
- 每次改代码先format、format-check，再编译/相关测试；全回归在初始基线与最终候选各一次，其间定向测试。
- 两序列全分辨率/目标1200，原质量门限、迭代数、词典及全局回环配置保持；新开关默认关闭，OpenCV默认1，BA原线程。
- 正式精度同时守卫progress与trajectory，两序列分别比较位移/旋转1m RPE与ATE；短段仅用于速度筛选。
- 每批≤10候选，连续3无进展停止，失败从接受源码回退并留patch；不得把旧未达标指标变成成功声明。

## Review Focus

- 大量有效旧点已集中/甚至超过预算：不丢旧点、不重排，不新增越额点（Task2）。
- 低纹理、双目失败及亚像素跨格：不填垃圾点，不把失败候选计入真实负载，跨格距离正确（Task2）。
- GUI重启/取消、嵌套headless及不同线程配置冲突：不在活动渲染期间抢改OpenCV全局状态（Task3）。
- 未完成序列/丢帧/评价失败：不能用部分轨迹或终局改善掩盖在线退化（Task4）。
- profile重叠、GUI播放限速及计时噪声：互斥计时、最快模式、交错至少3次，禁止挑最快值（Task1/4）。

---

### Task 1: 阶段计时与实际特征分布基线

**Files:** Create `src/extras/vslam_keyframe_localization/pipeline_profile.h/.cpp`, `tests/keyframe_pipeline_profile_test.cpp`; modify `euroc.h`, `euroc_cli.cpp`, `euroc_pipeline.cpp`, `CMakeLists.txt`, `cmake/Extras.cmake`, `tests/CMakeLists.txt`.

**Interfaces:** 新增 `StereoConfig::profile_stages=false` / CLI `--profile-stages`，`--baseline`重置；`PipelineProfiler(output, enabled)` 提供 `BeginFrame(int)`, `Stage(const std::string&)`, `EndFrame(const StereoFrame&, cv::Size)`, `BeginFinalStage(const std::string&)`, `EndFinalStage()`, `Finish()`。空间统计纯函数 `FeatureDistribution MeasureFeatureDistribution(const std::vector<Observation>&, cv::Size)`：48格计数、valid_count、occupied_cells、max_cell_fraction、normalized_entropy。默认构造未计时阶段无文件/计算开销。

- [ ] 在隔离副本检查源码/头/测试/CMake，Release/extrasON/MH路径/固定词典配置；format-check、完整编译、`cmake -E chdir build ctest --output-on-failure`保存原始基线日志及退出码。配置路径与ROOT一致，不安装依赖；`-j4`，不对未运行测试宣称通过。
- [ ] TDD新增profile测试：48格均匀/单格集中/空点/边界非有限点、诊断关闭不产文件、CSV字段与非负互斥计时、final阶段不混入frame、写入失败明确抛错。先记录RED，再实现。
- [ ] 输出 `pipeline_profile.csv`（固定必需列frame_id、online_total_ms、feature_count、occupied_cells、max_cell_fraction、normalized_entropy，顶层阶段列为阶段名_ms）及 `pipeline_final_profile.csv`。阶段枚举/字符串使用设计列出的互斥顶层分组；BeginFrame在before_frame等待之后，EndFrame放在发布和周期输出之后，不能漏掉publish或周期写出；末帧在线汇总写出归入final output。
- [ ] 仅在enabled时计算分布、写缓冲CSV；累计记录与原frame_ms区分。p50/p95由实验脚本从原始CSV精确计算，避免近似分位数/无限保存图像；run.json增加profile启用信息。
- [ ] pipeline现414行，接线后不得超过500；若需拆分，仅把既有run.json清单写出原样迁到 `stereo_run_summary.h/.cpp`，全字段必须保留。此为本任务允许的职责拆分，不扩展架构。
- [ ] format→format-check→build；新增测试及extra_stereo_keyframe/extra_stereo_geometry/extra_runtime_model相关定向测试通过。保存源码快照、diff、日志、self-review与报告到ROOT本任务记录；不提交Git，不自行spawn reviewer。

### Task 2: 有预算和质量约束的空间均衡 Add

**Files:** Create `src/extras/vslam_keyframe_localization/spatial_feature_selector.h/.cpp`, `tests/keyframe_spatial_features_test.cpp`; modify `stereo_frontend.cpp`, `stereo_keyframe.h/.cpp`, `euroc.h`, `euroc_cli.cpp`, `euroc_pipeline.cpp`, `pipeline_profile.h/.cpp`, `tests/keyframe_keyframe_test.cpp`, CMake清单。

**Interfaces:** `StereoConfig::balanced_features=false` / `--balanced-features`（baseline重置），`StereoFrontend(camera, photometric_stereo=false, balanced_features=false)`追加默认参数保兼容。`SpatialFeatureSelector(cv::Size, existing_observations)`持有8×6区域真实负载与待选候选；`SetCandidates(const std::vector<cv::Point2f>&)`接收GFTT质量顺序；`SelectBatch(int limit)`稳定按格负载/格行列/候选原顺序挑点；`Accept(const cv::Point2f&)`只在点通过双目/距离/深度后计入真实负载。可用等价小接口整理内部状态，但对外责任不能漂移，变更签名先报主Agent记录。`FeatureAddStatistics {int detected=0, attempted=0, accepted=0, batches=0;}`定义在selector头；Add和StereoKeyframeInserter::TryInsert追加可选 `FeatureAddStatistics* statistics=nullptr`，保持既有调用兼容。TryInsert被拒绝时保留试探的detected/attempted/batches但accepted必须为0，不能把试探点当正式新地图点。Profiler以 `SetFeatureAddStatistics(int detected,int attempted,int added,int batches)`接受纯数值；可选追加CSV列features_detected/features_attempted/features_added/feature_batches，原必需列不变。

- [ ] RED测试：均匀可行48格/96点时每格2；高度集中旧点完整保留且优先填稀疏格；n≥T不新增；纹理空格允许空；稳定顺序和跨格10px检查；失败候选不算占用；无候选提前结束；无有效双目不建Landmark。子像素跨格需按最终有效坐标归格。
- [ ] legacy Add代码保持原逻辑；均衡分支同掩膜/质量0.008/minDistance10/blockSize5的GFTT maxCorners=0产生全质量候选，分批细化/MatchStereo。最多3批，总尝试≤3×初始缺额，真实新增≤初始缺额，不强删/重排已有点。候选失败不占地图ID；最终坐标的新点距离已有点和已接受新点均≥10px。
- [ ] 同一批用暂定负载选点；批验证后用真实Accept负载决定后续选择，所有未通过者不能污染真实负载。未知不可靠区域不降低任何原几何门限。
- [ ] 扩展近点关键帧试插入测试，证明启用均衡后的试插入仍等价于同配置的一次正常Add，失败试插入不改变帧/地图。原有跟踪/PnP/回环ORB无参数修改。
- [ ] profile记录均衡开关、候选尝试/新增数量（在独立统计或新增输出中实现，不让关闭profile也做大开销）；格式/构建/相关几何、关键帧、回环特征、runtime定向测试；保存快照/报告。此任务单线程，不同时改线程数。

### Task 3: OpenCV线程生命周期与GUI并行守卫

**Files:** Create `src/extras/vslam_keyframe_localization/opencv_execution.h/.cpp`, `tests/keyframe_opencv_execution_test.cpp`; modify `euroc.h`, `euroc_cli.cpp`, `euroc_pipeline.cpp`, `runtime_controller.h/.cpp`, `tests/keyframe_runtime_integration_test.cpp`, CMake清单。

**Interfaces:** `StereoConfig::opencv_threads=1` / CLI `--opencv-threads N`（baseline重置）；`OpenCvThreadLease(int threads)` RAII，禁止复制移动；同设置可嵌套，活动租约不同设置立即拒绝，最后租约释放后恢复之前设置。校验 1≤N≤max(1,hardware_concurrency())，记录requested/actual/backend。GUI controller在worker启动前持有租约，析构先join再释放；ProcessEuroc持嵌套同设置租约，移除原直接setNumThreads(1)。headless直接持有租约，异常/取消均恢复。

- [ ] RED/GREEN：非法0/负数/超过本机逻辑核数拒绝；真实cv::getNumThreads可观测设置；同值嵌套不提前恢复；冲突线程/构造失败不篡改active配置；异常析构恢复；重复1/4（若本机支持）顺序运行均可。不得仅测自写变量而不查OpenCV状态。
- [ ] 构造成员顺序保证worker不早于租约启动；Restart整个controller存活期间线程配置固定，工作中不重配。不同设置不支持同时运行，不悄悄串行阻塞死锁。
- [ ] 既有RuntimeWindow不新增文字或控制。为runtime integration支持测试环境 `KEYFRAME_TEST_OPENCV_THREADS`，增加4线程控制回归实例（硬件不足则明确跳过/记录）；验证暂停/单步/运行/重启与旧snapshot不可变。实际Qt窗口测试保持最快index4；不把播放限速当运算速度。
- [ ] 在GUI控制测试增独立33ms heartbeat记录event-loop间隔p95/max并确认至少发生事件、控制行为正确，不硬断言每次33ms或把offscreen宣称实际屏幕FPS。基准比较同显示环境，暂停等待不计入性能样本。
- [ ] BA线程、RNG种子、迭代数等不改；不加外层算法线程池。格式/构建/线程生命周期及runtime/回环定向测试，保存报告、差异、快照。

### Task 4: 冻结基准、单因素实验、审核与交付

**Files:** experiment `experiments/frontend-balance-speed-261023/` 内新的Python runner/汇总/fixtures与结果（不得修改旧runner/评价器）；更新本批三文件与新的运行说明。若需要C++缺陷修正，必须经主Agent审核，不在实验中自行调质量门限。

**Interfaces:** 原生P0/P1/P2分别保持 `--global-loop-closure --loop-vocabulary 固定文件 --global-iterations 100 --stereo-cycle --no-gui --profile-stages`；只按P1加balanced或P2加opencv线程。MH01=`/home/huminghao/data/euroc/MH_01_easy/mav0`；KI输入=`ROOT/runtime_data/kitti00_adapter/input/mav0`，评价=`.../evaluation/mav0`。原始GT/物理cam0评价，1m端点继承旧3555/4540完整参考并逐行核对。fresh baseline不能用上批不同环境总时长代替。

- [ ] 先冻结未修改算法P0及其profile版本的源码/命令/二进制、CMake/compiler/dependency、数据/GT/标定/索引/评价器与端点哈希；测试profile开/关短段的点集、ID/观测/追踪字段相同，姿态数值差报告，不以rounding造一致。
- [ ] 同一Release候选二进制使用显式开关对比默认legacy、balanced×threads。每模式输出新目录拒绝覆盖；记录原生PID/退出/reaped和输入/二进制前后哈希；不在native运行中改/编译源码。
- [ ] 性能筛选固定前400原始帧，profile一致、完整优化设置不变，在线与最终阶段分开；每对设置交错3次（baseline/candidate/baseline/candidate/baseline/candidate），保存原始值取运行间中位数。GPU/GUI/外部负载及线程环境记录；顺序控制温度缓存的策略固定。短段精度不用于正式达标声明。
- [ ] 正式P0与P1先各跑两数据完整原生；P1接受与否由主Agent按两阶段六指标、空间均值守卫决定。若P1失败，源码候选回到P0，P2不得把未接受均衡混入收益。P2首试4线程，必要时独立2/6，每批最多10候选且3连续无效停止；筛选胜出候选仍必须完整精度验证。
- [ ] 原 `scripts/evaluate_euroc_distance.py` 的完整JSON/段对与原ATE算法做固定支撑评价，不改脚本；旧KITTI1s评价No error pairs如实保留，可复用上批已审ATE-only函数/等价性fixture而不改评价定义。检查两数据完整3682/4541帧、无失效/丢帧、3555/4540段。progress与trajectory分别位移/旋转/ATE逐项≤fresh baseline，目标0.5%/0.001deg/m仍如实判失败或通过。
- [ ] 完整相同帧ID集合均值：占用格数≥P0、最大单格占比<P0、熵>P0；同时报告p95/最坏帧及设计固定帧图与真实点数。空间分布失败不能仅用漂亮截图通过。最终加速目标是在线mean及p95对P0均至少20%，相对P1增益亦列出。
- [ ] 最终候选format/format-check/fullbuild/fullCTest；最终完整代码审查（主Agent发fresh reviewer），一批修正及限定复审，必要时仅重跑受新改动影响验证，不反复无意义重测。
- [ ] 交付ROOT前核对273文件原快照以保留用户改动；只同步本任务审核文件，先备份每个重叠文件；ROOT格式/编译/定向测试。实验失败改动回退到接受快照，保留全部失败证据，不宣称未达目标成功。
- [ ] 本批三文件、最终结果/命令/指标/失败/模型与技能/裁定记录持久化；旧V201失败不冒用为本批独立通过。不自动修改标定/初始化或推Git，不删除未提交源副本。

## Self-review

Task1/2共享profile和euroc配置：Task1定义诊断，Task2只增均衡字段，不改时钟口径。Task2/3共享配置/CLI/CMake：分步接线、baseline全重置。Task3/4共享线程/GUI接口：先功能审核，再采样。Task1/4统计字段同一口径；Task2/4全部帧分布，非不同关键帧集。Task1无算法变化，Task2仅空间因子，Task3只提供线程能力，Task4实验逐因素启用。实验本身需要等待主Agent接受后续候选，不表示中途询问用户许可。审核五类风险均有对应测试或固定审计。原方案用户已批准“写计划后按方案开始实施”，执行方法已给定，按现有授权直接进入implementer任务，不再重复请求实施确认。
