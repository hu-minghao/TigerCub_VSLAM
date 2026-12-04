# S2 Raw Stereo Frontend and Model Pixel Factors Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 在已提交S1上接入原始鱼眼生产前端及四维像素观测因子，复用当前逐帧流程和普通BA，保留校正针孔数值路径。

**Architecture:** 图像处理模式显式选择rectified/raw，原始路径复用8d4c80d的曝光、视线匹配、anchor和模型投影桥。独立观测契约给现有Observation附加不可变身份binding，像素仍只有原字段这一份权威值；残差工厂选择旧三维兼容因子或原始四维/单目二维因子。同一工厂贯通pose-only、同步BA和BundleWorker，地图拥有权仍属S3。

**Tech Stack:** C++17，现有Eigen/OpenCV/Ceres/CMake3.16，异常检查型C++测试。

**Spec:** [已确认完整设计](../specs/2026-11-07-unified-vslam-system-design.md)，特别是5–7节及S2。用户本轮明确“先完成原始鱼眼生产前端及四维观测因子接入”，功能优先、精度耗时仅记录。S1提交94a296bcb78a753594206315d78b1bec0b38bd4d；复用来源8d4c80da21e7658be36a350d536d422482054036。

## Global Constraints

- C++17、Google/.clang-format；本批新建/实现功能cpp不超过500行，已有552行pipeline需提取收尾组合后再接入。
- 默认仍为校正路径，保留原Camera赋值、原remap、旧三维BundleCost/BundleInlier及权重/Huber1分组、阈值、窗口活动点/固定历史边界与顺序。禁止用context.nominalCamera回写旧Camera。
- raw工作域为原始物理左右像素、参考系physical_cam0、实际二维右目坐标；不补造缺失right_y、不使用水平视差/正z裁剪全部鱼眼观测。
- 单次观测组仅加入一种因子；禁止把派生源像素当独立测量加入。权重继续为原有标量sqrt-information，原始双目单组4D Huber1，单目2D；兼容路径保留3D（单目第三维0）。
- 不整体覆盖donor reader、优化器、pipeline；复用必要算法，不迁入双阶段/离线补全回环、BA-odom扩展或新的地图拥有权。
- raw阶段支持CLI/headless普通跟踪、曝光、anchor、near keyframe、temporal cycle、普通local/global BA、在线轨迹与profiling。raw未适配的回环/pose graph/local-map/multiview/joint/dense/photometric bundle/惯性/support diagnostics/旧档案输入及map导出必须显式拒绝；针孔原选项不变。raw GUI地图导出/交互joint不支持，CLI必须--no-gui；普通frame诊断hooks可测试。
- 新观测binding只用于live数据；legacy archive01/02继续按旧格式读写，不声称其保存新身份。raw map_input/save_map明确拒绝，不静默丢标定；档案升级留后续阶段。
- 根PROJECT_SOURCES/PROJECT_FORMAT_FILES、cmake/Extras.cmake、tests/CMakeLists.txt同步。每批format→format-check→build→相关CTest；阶段结束完整回归。CTest使用`cmake -E chdir build ctest`，禁止零项假通过。
- 数据、标定、GT、旧冻结协议/控制不改写；本批新结果放results/unified-system-s2-261107，记录放experiments/unified-system-s2-261107。raw基础配置与旧回环控制不同，不称等价；不为指标调参或设数值门槛。
- 不推送，不覆盖用户改动；已在受管理linked worktree。按明确任务委派implementer，额度/工具不可用则记录后inline续作，最终独立审阅。

## Review Focus

1. 默认后台BA漏传raw几何：worker的复制任务必须调用与同步BA相同的因子工厂；有非平行/负z综合测试。
2. 依据相机类型而非测量域猜因子：即使raw平行针孔也必须用完整像素对；right_y缺失拒绝，legacy仍忽略其right_y。
3. 观测双副本漂移/身份复用：binding不复制像素，下一帧MeasurementId更新而TrackId保留；同帧重绑定幂等，point别名不改变TrackId。
4. raw路径走到隐蔽针孔功能：配置/hook在输出或线程启动前明确校验，不静默忽略请求；已有针孔选项回归保留。
5. 原始图像/曝光或输出参考系错误：16位精确右移8、曝光严格对齐、gain=previous/current、raw rectification=I、标定与域写入run.json；完整1927帧验证。

## 文件划分

新产品：observation_contract.{h,cpp}、camera_projection_cost.{h,cpp}、stereo_factor_factory.{h,cpp}、stereo_model_tracking.cpp、raw_stereo_frontend.{h,cpp}、raw_stereo_input.{h,cpp}、exposure_temporal_flow.{h,cpp}、stereo_patch_geometry.h、euroc_pipeline_finish.{h,cpp}（收尾提取，以实际最小闭包为准）。

修改：image_geometry.h只读模型/旋转访问；euroc.h接口/字段；bundle_solver/internal/worker、stereo_optimizer/tracking_adapter、reader/frontend、anchor/keyframe/cycle、relocalization、pipeline/config、CLI、run summary及三处构建清单。测试新增contract/factors/model optimizer/raw input/raw frontend与既有关键帧/曝光/cycle/配置回归。预计35～45个代码/构建/测试文件、约2500～4500行，多为定向复用；实际统计记录。

## Task 1: 观测契约、因子工厂及普通优化贯通

**Files:** 新建observation_contract.{h,cpp}、camera_projection_cost.{h,cpp}、stereo_factor_factory.{h,cpp}、stereo_model_tracking.cpp；修改image_geometry.h/euroc.h、bundle_solver.{h,cpp}/internal.h、bundle_worker.{h,cpp}、stereo_optimizer.cpp；新建tests/keyframe_observation_contract_test.cpp、keyframe_model_factors_test.cpp、keyframe_model_optimizer_test.cpp，扩展既有window/worker测试及三处CMake。

**Interfaces:**
- `using SessionId=uint64_t; using TrackId=uint64_t; using MeasurementId=uint64_t; using ObservationGroupId=uint64_t;`，进程内唯一SessionId由`NewObservationSession()`生成（跨进程不承诺全局ID，S4另定持久namespace）。
- `StereoFactorKind {kRectifiedStereo,kModelPixel}`。`StereoObservationGeometry(Camera legacy_camera,shared_ptr<const StereoModelContext> physical,shared_ptr<const StereoModelContext> working,ImageGeometry left,ImageGeometry right)`；只读camera/model/left/right/kind。校验两域一致、CameraId不重复、版本/模型/旋转与两context一致，raw不凭legacyCompatible改为三维。
- ImageGeometry增加只读`sourceModel()/workingModel()`返回const CameraModel&及`sourceFromWorkingRotation()`返回const Matrix3d&，不暴露可变spec。
- `ObservationBinding {SessionId session; int frame; int64_t timestamp; ObservationGroupId group; TrackId track; array<MeasurementId,2> measurements; array<double,2> exposure_seconds; shared_ptr<const StereoObservationGeometry> geometry;}`；Observation末尾追加`shared_ptr<const ObservationBinding> binding`，保留原字段顺序/默认值与aggregate调用兼容。
- `CameraPixelMeasurement`含MeasurementId/CameraId/geometry_id/calibration_version/domain/timestamp/exposure_seconds/source_camera_id/pixel和`uint8_t valid_components`（U=1,V=2）。`StereoMeasurementGroup`含session/frame/group/track/optional<int> landmark、最多2个per-camera测量、kind、sqrt_information、noise_version、residual_dimension。像素从Observation当前字段生成，不在binding重复存储。
- `ObservationPublisher(SessionId,shared_ptr<const StereoObservationGeometry>)`；`void Stamp(StereoFrame&,double left_exposure_seconds=0,double right_exposure_seconds=0)`为同帧幂等、新帧新MeasurementId但保留TrackId。新track独立分配；绑定foreign session拒绝。曝光0表示不可用；同帧已知元数据不得漂移。timestamp语义是同步CSV采集时间，曝光不改变时间原点；measurement source明确为working-image pixel，不生成派生源像素组。`StereoMeasurementGroup DescribeObservation(const Observation&)`读取当前point为landmark，不由binding保存可漂移point。兼容右v缺失可标U-only，raw必须完整两维或完整单目不可用对。
- `StereoFactorFactory(Camera,shared_ptr<const StereoObservationGeometry> geometry={},SessionId expected_session=0)`；`unique_ptr<ceres::CostFunction> MakeCost(const Observation&) const`、`Inlier(pose,obs,point,threshold)`、`ValidMeasurement`、`Valid`、`kind`。无geometry是显式legacy兼容API；生产有geometry则校验binding身份/模型，无binding仅legacy兼容调用可用。
- CameraProjectionCost复用donor数学/导数桥。raw StereoProjectionCosts仅接受真实right_y，不保留donor“legacyCompatible自动补齐右行”的分支。
- `StereoOptimizer(Camera,shared_ptr<const StereoFactorFactory> factory={})`保留现有单参数构造；raw Track分派`TrackModelPixels(factory,...,camera,...)`，legacy代码保留；Bundle用同一factory装配既有窗口。`SolveWindowBundle(const StereoFactorFactory&,data,iterations,checkpoint)`增加重载；旧Camera重载构造legacy factory，不改窗口装配次序/固定边界。`BundleWorker(Camera,window,iterations,shared_ptr<const StereoFactorFactory> factory={})`工作线程携带同一不可变工厂。

- [x] 写并注册RED：标定/域不一致拒绝、Stamp幂等/跨帧身份/point别名、raw缺失右行拒绝；工厂legacy残差/两类Jacobian与独立差分；raw4D对right_y有响应、legacy3D没有；单组残差维数/Huber分组；raw mono2D；有限负z方向与非平行左右外参。
- [x] 先编译确认缺失接口RED，再定向移植桥与契约/工厂。legacy MakeCost调用原BundleCost、Inlier原BundleInlier；不复制/改写旧Projection算式。
- [x] raw Track移植donor staged pose流程，仅正z视线子集进入普通PnP，原始模型残差覆盖全部有效域；保留10/5迭代和15点门限，不在失败时部分提交raw frame。legacy Track保持原行为。
- [x] 共享普通BA solver保留pose/point装配顺序、fixed_count/历史边界、Huber1、3.5阈值和线程/求解预算。worker的实际solve路径必须用工厂，不能仅在构造器存一个未使用成员。
- [x] format/check/build；新增3项、既有stereo/window/worker/alias/runtime-model相关CTest均实际执行。最终全套由Task4运行。

## Task 2: 原始输入与生产前端策略

**Files:** 新建raw_stereo_input.{h,cpp}、raw_stereo_frontend.{h,cpp}、exposure_temporal_flow.{h,cpp}、stereo_patch_geometry.h；修改euroc.h、euroc_reader.cpp、stereo_frontend.cpp、stereo_anchor.{h,cpp}、stereo_keyframe.{h,cpp}、stereo_temporal_cycle.{h,cpp}；新建raw_input/raw_frontend/exposure测试，扩展既有keyframe/cycle/calibration测试与三处CMake。

**Interfaces:**
- `StereoImageMode {kRectified,kRawModel}`定义在euroc.h；StereoConfig追加`image_mode=kRectified`；`EurocReader(path,mode=kRectified)`，`imageMode()`、`model()`返回所选工作context。默认既有getter/数值不变；raw绕过stereoRectify/remap，选physicalModel、rectification=I、camera为物理左nominal，仅作兼容标量，不可解释raw投影。raw的rectifiedModel可为空并写明availability。
- StereoImages末尾追加`double left_exposure_seconds=0,right_exposure_seconds=0`；raw输入辅助读取8位/16位（精确>>8）和可选exposure.csv，header/时间/正整数ns及列表长度严格校验；无曝光保持0、gain回退1。
- `StereoFrontend(Camera,bool=false,FeatureParallelExecutor*=nullptr,shared_ptr<const StereoModelContext> raw_context={})`；Track追加`double exposure_gain=1`默认参数；raw_context仅由显式raw选项传入，不能根据calibration猜策略。RawStereoFrontend组合完成Track/MatchStereo/Add，raw模型/外参为几何权威，不使用传入nominal Camera作投影或range计算；旧三方法分支保持数值与顺序。
- AnchorPatchTracker、StereoKeyframeInserter构造器末尾追加optional raw_context；raw anchor用donor tangent-plane WarpHostPixel，旧路径原算式保留；CountNear用rig三角化range，保留35*baseline和100/70门限。
- StereoTemporalCycle追加显式raw模式/曝光gain的兼容默认参数，legacy构造保留原LK；raw复用ExposureTemporalFlow严格反向检查。新增FilterRecovered保持旧点无效右轨迹时降为单目；只在raw恢复分支使用。

- [x] RED：raw图片逐像素/16位变换、两种ImageGeometry域、strict exposure输入错误；legacy原remap仍全等。raw不同右行/非平行rig匹配与Add，负z有效视线，左无效方向不添加点。
- [x] 原始策略按source闭包复用：Track右x/y同时按左位移传播；stereo初值复用完整右点或rig投影5m；FB<.5、error<20、Triangulate(.3,65)，可选光度细化后重验；legacy保持同行/视差门限。
- [x] exposure无gain场景与普通LK一致；gain .5/2重试只在有效轨迹严格增加时采用。anchor/near/cycle按audit记录原算法；不新增mask/静止策略。
- [x] format/check/build；raw输入/前端/曝光、原calibration/keyframe/cycle及Task1测试通过；所有新cpp<500。

## Task 3: 共用流程装配、CLI与支持边界

**Files:** 修改euroc_pipeline.cpp、stereo_relocalization.cpp及声明、stereo_pipeline_config.cpp、euroc_cli.cpp、stereo_run_summary.{h,cpp}和必要runtime启动校验；新建euroc_pipeline_finish.{h,cpp}提取收尾；新建/扩展pipeline config/CLI/raw integration测试与三处CMake。

**Interfaces:**
- CLI `--image-mode rectified|raw`，缺省rectified；raw CLI要求--no-gui（本阶段不改GUI/map导出）。非法模式/不支持组合在启动线程/创建输出前拒绝，不能静默关闭请求。
- ProcessEuroc选reader.mode，构建StereoObservationGeometry、ObservationPublisher(NewObservationSession(),geometry)及同一共享StereoFactorFactory。显式raw上下文传至frontend/anchor/inserter/optimizer/worker，rectified使用原Camera值。
- 所有进入pose优化/BA的production观测先Stamp：stereo/cycle后、anchor rematch后、Add/TryInsert后、local-map新增后；既有同帧Stamp不换ID。Relocalizer::Recover增加optional `std::function<void(StereoFrame&)> prepare`参数，在描述子构造观测后/optimizer前调用；旧调用默认空保持兼容。
- pipeline raw Track/cycle传previous/current曝光比例；raw恢复调用FilterRecovered；common共享逐帧预测/跟踪/接纳/普通BA顺序，不重写地图拥有权。最终普通帧pose refinement继续同一工厂。
- 提取收尾函数保持原调用顺序和全部选项，使用明确定义的finish context引用组合，pipeline及新cpp各<500；不创建第二套raw主循环。
- run.json新增image processing、pose_frame、source/working标定fingerprints、左右ImageGeometry ids/坐标域、factor_kind/noise_version与session_id。legacy旧字段含义不改；raw未运行的global/joint阶段明确反映配置。

- [x] RED：raw未适配组合逐项拒绝；rectified既有所有选项仍沿用原验证。raw不允许loop/posegraph/local-map/multiview/photometric_bundle/joint/dense/inertial/support/map_input/save_map；允许ordinary BA、anchor、cycle、photometric_stereo、profiling、online log。
- [x] 接入默认BundleWorker，不把raw偷偷改为串行BA；没有第二个因子旁路。同一group不能同时装legacy和raw因子。
- [x] 短序列raw ProcessEuroc验证init→Track→local BA→drain→输出；synthetic nonparallel rig/negative-z fixture避免仅用真实数据掩盖pin假设。reader/optimizer/worker均收到同一identity。
- [x] 原针孔CLI/runtime/async/archives回归保持；raw map hooks/GUI交互joint明确拒绝。不要自动写无法自描述的legacy raw档案。
- [x] format/check/build及新配置/集成测试通过；root最终再核查36~45文件实际闭包。

## Task 4: 功能验收、审阅与记录

**Files:** experiments/unified-system-s2-261107/{source-manifest.json,s2-results.md,task_plan.md,findings.md,progress.md}及本计划。

- [x] 固定源码/来源适配与配置清单。保留S0/S1控制不动，明确raw候选基础profile与旧回环控制不同。
- [x] 最终format→format-check→full build→完整CTest，使用实际注册数量，不复用148旧计数。完整CTest包含MH_01全序列，复用为pinhole功能验收，不再额外重跑同配置。
- [x] 原始鱼眼1927完整基础流程：CLI --image-mode raw --no-gui，开启anchor、cycle、普通局部BA、在线日志；关闭未支持扩展及可选global BA用于完整在线路径，另短序列验证global BA。曝光使用现有CSV。完整性必须1927/1927有效、时间递增、身份/pose_frame正确、EOF排空完成；原分段评价可记录但不设分数门槛、不调参。
- [x] 独立最终whole-branch review关注Review Focus及未适配组合。重要问题补真实RED→GREEN和相关回归；不因功能优先跳过正确性。
- [x] 报告实际文件/行数、技能、通过/失败项目、功能范围和S3交接。若某数据流程失败如实报告并诊断，不能截断或伪造完成。未经指令不推送；本轮S2最终提交可在全部验证后创建本地checkpoint，Git沙箱权限按工具处理。

## 执行授权与自审

用户已确认完整系统设计、要求提交S1后进行S2，并明确本阶段先原始鱼眼生产前端及四维因子。基础core的选择已定，不重新询问目标/语言/执行方式。实现方法沿用仓库的明确任务implementer委派；必要时inline。前端独立audit与本计划匹配；pose-only/worker/fixed boundaries、像素单副本、raw右行、unsupported组合和输出参考系都有任务测试。观测binding不承担S3临时点接纳/ACK/MapFacade，也不伪装已完成持久身份档案升级。
