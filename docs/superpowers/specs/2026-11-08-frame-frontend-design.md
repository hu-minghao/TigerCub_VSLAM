# 帧级前端与关键帧策略工程落地

## 授权与来源

用户已要求：先提交当前代码，再将方案落地到仓库，然后开始修改。基线阶段提交 ef1d430；原设计完整归档于 docs/architecture/VSLAM前后端分离工程设计方案.md，第3节为本方案依据。沿用用户偏好：功能优先，耗时/精度只记录，不以调参掩盖功能失败。

## 最终目标及分期

最终达到输入有效性→锁定地图快照→预测→关联→鲁棒位姿→局部地图投影精化→质量与及时输出→关键帧提案/后端接纳的职责划分。相机适配与已完成噪声/观测契约继续复用。

- F1（本次实施）：提取真实生产 FrameTracker；增加统一 TrackingResult/TrackingQuality；在常规帧建图前调用独立 tracking 输出接口。跟踪算法、现有关键帧阈值和地图存储保持基线行为。
- F2：关键帧需求策略与局部后端接纳/资源反馈；临时双目种子和正式地图点分离；正式地图写入归局部后端，接纳/处理/取消都有可追踪生命周期。
- F3：前端每帧持有带版本的不可变 LocalMapSnapshot；跟踪地图选取、后端反馈版本/时间校验；预算和退化策略及完整局部地图适配。F2/F3必须各自补充细化设计、验收和实施计划，不把本次F1报告为第3节全部完成。

现阶段仅有视觉逐帧传播；IMU逐帧传播需在状态/时间窗口工程具备后另行设计。本期不恢复鱼眼矫正、不放开鱼眼原有不支持选项、不修改回环/归档协议。

## 现状证据

ProcessEuroc 目前直接调度 LK/双目/PnP/锚点精化/可选局部地图；keyframe 按首帧、gap>=5、观测<250、近点<100且新近点>70选取；前端直接添加持久地图点。后台BA在私有job求解，主线程帧边界写回；没有逐帧不可变地图版本句柄。输出在建图和BA调度之后。原始/矫正投影模型和噪声白化已经统一。

## F1模块职责

FrameTracker封装时域跟踪、双目关联、可选时序循环、RANSAC/pose-only、恢复重定位、锚点精化与失败回退、可选局部地图精化。由一个实例持有前端、优化器、锚点、局部地图缓存与重定位索引，按帧顺序调用。允许重定位器维护私有索引；Process不得向传入地图/历史创建、融合或删除正式点/帧。

流水线继续负责读取输入、帧边界后端结果应用、现有关键帧/地图写入及后端任务。FrameTracker接收只读history/points引用；这是F1调度一致的只读视图，不是不可变带版本快照。结果map_version为optional且F1明确为空；不得将session、tracking序号或global_epoch伪装为完整地图版本。

为现有归档、回环反馈与BA收尾保留少量兼容访问：frontend()/optimizer()/relocalizer()，以及RememberTrackingCaches(images,frame,telemetry)、RememberRelocalizer(images,frame,telemetry)和RefineReplayMap(...)；它们属于F1迁移接口，正式地图所有权在F2迁移。RememberTrackingCaches在既有multiview/BA之前更新锚点和局部地图缓存；RememberRelocalizer在BA之后的既有位置更新关键帧重定位索引。禁止合并这两个阶段。

## F1数据与质量

TrackingResult以值持有当前StereoFrame、TrackingQuality、pose_valid，以及optional map_version。包含帧ID和测量时间；观测仍保留已有相机/标定/噪声/track身份。结果复制不可修改内部跟踪状态或地图。

TrackingQuality包含最后一次外层主pose优化候选组数、其中最终保留组数、最终观测总数、该候选集合的保留比例、4×4网格覆盖率、可用双目数、归一化残差RMS与每组Mahalanobis范数P95（optional，明确单位无量纲）。输入cohort是在每次外层optimizer.Track前（Stamp后）捕获的唯一ObservationGroupId集合；锚点回退时同时恢复cohort。保留数是最终观测group与该cohort的交集，局部地图新加的group不冒充原候选内点，比例始终在[0,1]；最终残差/覆盖率则使用全部最终观测和最终位姿。初始化在Add后捕获初始cohort。空cohort时比例为空，不编造0或1。归一化残差复用现有StereoFactorFactory成本，patch权重只施加一次，不将鲁棒核当噪声；有效scalar维数按单目2、矫正双目3、原始双目4累计，排除矫正单目结构中的零行。

状态为Initializing/Tracking/Degraded/Lost，并提供重定位成功标志及原因。Degraded为F1诊断标签，不改变现有关键帧或剔除策略：成功但候选比例缺失或内点比例<0.5，或4×4覆盖少于4格，或残差统计不可用时为Degraded。最少跟踪支持仍为基线15；失败/非有限位姿/不满足SO(3)的旋转为Lost（正交性与det=1容差1e-6）且pose_valid=false。初始帧完成至少30个双目点建立后才发布有效初始化结果，不提前宣称初始化成功。

不能把参考真值ATE/RPE当作在线跟踪质量；不能把patch RMSE当作像素几何残差。

## F1发布时序与兼容性

PipelineHooks末尾追加tracking(const TrackingResult&)回调，保持现有aggregate及具名成员兼容。常规帧跟踪成功后，在关键帧判断/补点/BA提交之前调用一次；初始化帧在现有Add及最低支持检查通过后调用一次；失败帧先发布Lost结果（不入有效轨迹），然后保留原有partial输出与异常行为。初始化Add/最低支持失败也发布一次Lost；跟踪失败与恢复后双目校验失败用不同typed failure outcome保持原有错误文本及是否写partial轨迹语义。回调在处理线程执行，持有引用仅在调用期间有效；需要异步使用时复制结果。此契约针对新输入的逐帧跟踪；archive replay不伪造逐帧TrackingResult，保持原有地图重放输出。输入读取/标定失败发生在FrameTracker之外，保持原异常。

原hooks.frame继续提供建图后的完整GUI地图，online_odometry现有输出顺序与关键帧标记在F1保持兼容。本期提供新的早期结果接口，不声称旧GUI/旧CSV已经全部迁移到低延迟路径。回调本身可阻塞，F1不承诺实时截止时间。

## 算法保持与预算约束

原有默认/可选分支、曝光增益、时序循环过滤、重定位Canonicalize与Stamp、锚点失败回退、随机数调用顺序、pose-only迭代上限与关键帧规则保持。新增质量仅观测，不反馈选择。局部地图恢复继续使用既有实现与原配置限制。

代码C++17、无新依赖，功能cpp不得超过500行，新文件全部注册source/format/真实编译测试目标。提取应减少ProcessEuroc职责，禁止只添加一层转发而仍由pipeline决定跟踪阶段顺序。

## 验收

- TDD验证质量在raw/rectified、mono/stereo、相关噪声/patch权重下与独立oracle一致，RMS维数正确；空集/无效像素/失败状态/统计不可用显式处理。
- 真实FrameTracker测试正常跟踪、失败无地图写入、锚点失败回退、重定位/循环/曝光分支原有测试不退化；结果复制隔离。
- 生产管线回调测试：成功每帧一次、非首帧在关键帧映射前、初始化建立后、失败Lost先于异常、时间和身份可追溯、map_version为空；旧GUI/raw生命周期和archive/replay不退化。
- 每批format→format-check→build-j2→相关测试，最终完整CTest；MH01与已有raw鱼眼完整功能验证。记录精度/耗时，不额外设收益阈值，不忽略失跟、异常和不完整输出。
