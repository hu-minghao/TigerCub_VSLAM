# F2/F3：局部地图所有权、关键帧接纳与版本化跟踪快照

## 授权、目标及兼容范围
用户已要求提交F1并继续F2/F3实施；F1本地提交8e39fd0。沿用已接受的原设计§3及分期职责、C++17、功能优先、针孔矫正/鱼眼原图双流程；本文件细化已授权实现，不重新开启需求审批。执行brainstorming/grilling审查已有目的/约束，builder check检验实施歧义，再按writing-plans/TDD实施。常规参数和迁移选择由主Agent裁定并公开记录。

目标：前端只生产观测、临时种子与需求；正式地图唯一由LocalMappingBackend持有并控制写入；逐帧跟踪只读自包含、有限大小且带完整版本的LocalMapSnapshot；过期反馈不覆盖新地图；补匹配与局部优化有工作量上限。F1早期tracking和旧GUI/CSV时序、原始像素、双目真实匹配坐标、噪声白化契约继续保持。

本轮不实现IMU在线传播，不开启raw回环/归档/惯性/联合BA等其他原限制，不重新引入鱼眼矫正；不替换长期归档存储。长期地图和回环数据库可以增长，但前端选取/复制/投影工作必须有数量上限。时间预算是可配置的软降级门槛，不宣称硬实时截止。

## 决策与原则
1. **单写入者，先固定所有权。** LocalMappingBackend私有持有现有dense frames/points/keyframes，正式ID不重排。当前处理线程作为owner；现有BA worker只计算私有job。接纳与处理分离成有界消息/token，生产在早期tracking后处理并提交，再执行原GUI/索引阶段。本轮不增加第二个整图写线程；否则旧回环/GUI/归档的线程假设风险过大。以后可移动owner执行器，不把本轮报告成全异步建图或硬实时。
2. **兼容写入走受控事务。** 在线提案/普通帧提交/导入是owner方法；旧BA、回环、回放及finish调用通过命名原因的scoped writer adapter执行，只在owner线程允许、不得嵌套、不得保留可变引用。无公开mutable vectors getter。读取用const borrowed view（仅同步编排）或owned snapshot（跟踪）。异常后owner进入失败状态，禁止发布新的成功快照/继续接纳，不声称自动回滚旧插件内部写入；已发布owned快照不变。
3. **BA忙与建图接纳忙分开。** worker busy只表示该次可选BA无法提交，不能静默取消已接纳关键帧。首版只允许一个未完成接纳token，普通需求busy可显式defer；紧急需求返回显式RetryRequired，先完成/明确取消已有token，再获取新token/snapshot并按需重新跟踪、重建提案；不能复用旧packet或静默丢弃。生产每帧锁快照前结清pending，本帧内完成接纳与处理。新输入帧始终按ID连续记录。生产默认逐帧处理，不模拟无实际消费的队列吞吐。
4. **临时种子不是正式路标。** 双目检测/匹配返回camera-local xyz与原始左右匹配观测，point=-1、binding为空；不分配临时或正式路标ID、不提前转换世界坐标。后端通过接纳的帧位姿一次性转换、验证、分配连续ID并Stamp。拒绝/取消不留下路标；旧Add保留为共享prepare+promote兼容包装，不复制检测算法。
5. **快照版本覆盖同epoch局部写入。** Token含session、monotonic revision、geometry_generation、参考frame/time、calibration/noise identity。每次成功owner状态提交revision增加；几何/观测/alias改变generation增加，单纯按序append不改变generation。global_epoch仍是已有全局对齐标记，不能替代revision。失败事务封闭owner。旧快照跨BA/global swap保持自身不变。
6. **仅物化选中ID。** 不复制整个地图、不按max global ID分配带洞数组、不每帧Freeze全归档。solver复用TrackWithPointLookup；质量、anchor、恢复及local-map也使用ID查询。丢弃可选候选可降级，缺失必需观测必须显式裁剪并记录，不能拿错point slot。

## F2：需求、临时种子与生命周期

`StereoSeed`持有measurement（point=-1/binding为空）及left-camera position。两种frontend增加PrepareSeeds，legacy Add共享实现；保留GFTT/LK/几何/深度阈值、检测与匹配顺序以及raw range/rectified z区别。Near trigger仍用trackedNear<100、addedNear>70及35*baseline，但只检查seed，不调用会写入正式地图的Add探针。拒绝不重复检测；接受沿用同一批seed。

`KeyframePolicy`是只读需求策略：初始必需；低支持<250或TrackingState::Degraded/relocalized为urgent；原frame gap保留；补充位移>=0.15m、旋转>=0.12rad、中位视差>=12px、距上一关键帧>=0.5s、低覆盖<4格及可靠双目<80等证据。新增非紧急触发至少距上一KF2帧；gap仍使用配置值；有空闲资源即可接纳。Near supply只在其他条件未触发且trackedNear<100时prepare一次种子以判断。Lost不能提出成功关键帧。政策字段均可单测，真值不进入在线判据。

`KeyframeProposal`按值持有tracked frame、seeds、source token、reason bits、urgency、左右曝光秒数及near/evidence；不得借用图像/可变map。`KeyframeTicket` owner/session/serial不可混用；ticket owner是每个backend实例唯一nonce，即使两个实例使用同一session也不能互用。生命周期Proposed→Accepted→Processed或Proposed→Rejected/Deferred，Accepted→Cancelled；Processed/Cancelled为terminal，重复Process/Cancel或外来ticket拒绝且不改变地图。一个pending slot；urgent busy须先处理已有slot再重试，维护可延期工作先降级。接受仅预留token；新提案和ticket要求source revision/generation与当前完全相同（append容忍仅适用于BA反馈），处理前校验frame/time、标定/噪声、支持和全部seed；分配ID发生在提交前最后阶段。普通帧必须连续写入，不能因为关键帧被defer而丢帧。初始化最低30有效双目支持失败保持Lost/原异常。

每次生命周期事件可从PipelineHooks末尾新增keyframe回调同步读取，并输出keyframe_events.csv；包含serial、frame/time、source版本、原因、状态与取消/拒绝原因。任何accepted均有且仅有一个终态；正常收尾drain，异常/取消明确cancel pending。

LocalMappingBackend拥有publisher/context；向外提供const map读取、CurrentToken、提交普通帧/处理ticket/导入及受控writer。legacy writer adapter一律按geometry更新；append-only仅由封闭的CommitOrdinary/Process路径产生，防止调用者错误标记已有几何修改。按实际是否改变状态推进版本；不因noop BA Apply递增generation。scoped adapter是旧插件迁移边界，不是无约束可变getter。finish context改传owner，在owner adapter内执行旧收尾实现。

## F3：快照、候选及预算

默认`TrackingBudget`：max_frames=64、max_points=6000、max_observations=2000、max_local_candidates=1200、max_local_additions=200、max_recovery_entries=20、pose_iterations=10、pose_refine_iterations=5、soft_time_ms=0（关闭软时间门槛）。max_frames>=2、max_points/max_observations>=30，其他整型上限验证正数；soft_time_ms允许0且有限。CLI至少提供points/frames/observations/candidates、pose/refine iterations和soft-time；配置/运行清单记录全部值。框架不对总归档大小承诺常数内存。

`LocalMapSnapshot`私有拥有选中frame/point值、ID索引、token、selection统计与必要alias映射，公开const查询；FrameTracker消费shared_ptr<const ...>贯穿常规帧。初始化例外：pending尚无地图，成功发布必须描述已提交后的新快照与版本，不能把新建点残差标为提交前版本；初始化失败保留提交前版本。选择只扫描有上限的最近frame/KF/请求host，不枚举全历史或全地图。必选最近两帧预测状态及最近帧观测（超上限在最多4*max_observations的扫描内做确定性网格均匀裁剪并报告；超扫描上限也明确记录）；优先保留这些point，再加入anchor host pose、有限recovery entry和局部共视候选。host observations和point物化也有限；高ID不扩大分配。所需alias raw与canonical ID来自同一锁定owner边界，两者均使用该边界的canonical位置并原子计入点预算，不能恢复后再读取live geometry。

正常选取最近关键帧窗口时，窗口外历史不属于未完成工作，不标记truncated，也不因此触发Degraded/紧急关键帧；显式host/point需求未满足及实际观测裁剪仍标记截断并保留降级语义。

恢复使用快照内有限entry与point集，不从live map补查。Relocalizer提供有上限的entry要求，新的lookup Recover仅考虑快照可用entry/point；missing候选过滤，cap/truncation进入诊断。保留旧dense Recover供兼容；长期全域回环仍原模块负责。该选择有意限制一次恢复工作，不能宣称与无界全历史恢复数值等价。

FrameTracker主求解调用lookup adapter，quality新增lookup入口且保持公共frame全局ID及binding身份；anchor按host/point ID查询，missing optional host跳过并计数。缓存只保留配置上限数目的image/patch/entry供当前跟踪，回环长期索引不在此预算内。旧F1 dense入口如保留只能作为测试/兼容适配，不允许生产借用live vectors。

`RecentMapTracker`新增独立model-aware局部投影/patch关联路径，不改全局HistoricalLoopMatcher：使用bound working geometry ProjectLeft/Right、WarpHostPixel及实际LK左右坐标，通过生产frontend stereo+prepare Stamp后使用同一bound optimizer/factory。按snapshot candidates/attempt/addition上限，保留无新增匹配时原frame不变；加入>=10且优化通过、位姿位移<0.1m/角度<0.03rad才接受。raw按模型有效性/正range判断，不能统一使用正z或右目同v；KB4背向可见点有测试。完成后仅移除raw local_map_tracking一项限制，其他限制保持。

数量预算始终生效；可选软时间门槛在阶段边界检查，超预算优先跳过anchor/local-map/额外seed探针等可延期工作，输出Degraded+原因与计数，不跳过必须的位姿支持校验，不承诺硬deadline。实际计数进入tracking result及frontend profile（新增独立CSV可避免破坏既有schema）。

## 后端反馈及局部BA工作上限

反馈tag含提交revision/generation、参考KF的frame/time、session、calibration/noise；仅接受同session/context/generation、source revision不在未来、参考frame/time仍匹配且时间不倒退的反馈。append后的revision可不同但generation须相同；global/alias/BA几何提交使旧generation失效。过期结果显式RejectedStale，不改地图。最近一次BA Apply与新Submit分开，先由owner提交Apply并推进版本，再捕获新job tag；不能在Submit内部偷偷应用旧结果后用旧tag标记新job。

生产background worker新增tagged接口；legacy接口行为保留供既有调用。finish也通过校验应用，不可绕过。local BA默认上限：active KF仍config.ba_window，固定边界最多8 KF，点6000、观测/残差组12000、迭代仍config.ba_iterations。只扫描被选中的KF和有上限的观测，未参与优化的观测不得误删。dense/inertial/global最终优化维持原协议，预算记录明确哪些适用；不声称全局优化有硬时间上限。后台BA忙跳过一次优化与已接纳KF处理终态是不同事件。

局部dense路径保留上述active KF与固定边界，并额外选取至多config.ba_window个最近普通帧（anchor属于active KF窗口）；普通帧候选最多检查max_observations个尾部frame slot，空帧或无效候选同样消耗扫描额度。所有点/观测组继续共享同一预算，未选中的旧普通帧不参与该次局部优化；最终全局joint优化范围保持原协议。额外提供明确阻塞的WaitUntilIdle，只等待worker计算完成，不应用结果也不停worker；正常逐帧前端不调用它，供确定性验证及显式drain使用。

迭代预算保留现有求解语义：ordinary/background局部BA一轮，dense joint局部BA最多两轮求解/剪枝；config.ba_iterations为每轮Ceres上限。因此dense总迭代上限最多为两倍配置值，元数据必须明确轮数及每轮上限，不把它报告为总迭代上限。

## 验证及交付

每个功能任务TDD，format→format-check→完整build-j2→相关测试；功能cpp<=500，新文件注册root source/format与真实编译目标。无新依赖，不修改build生成目录。新实现阶段不自动提交/推送（本轮用户明确要求提交F1，F2/F3后续变更留可审查）。独立任务审查与最终整体审查。

验收必须覆盖：seed无ID/取消零写入/同一prepare与legacyAdd等价；policy边界和真实资源忙；foreign/stale/duplicate ticket、accepted终态唯一、初始化失败原子性；所有正式写入受owner约束及跨线程拒绝；高稀疏ID、snapshot跨BA/global写入不变及新版本变化、同epoch BA版本、恢复/alias/mandatory截断；raw/pinhole局部匹配、真实右v与KB4负z；过期反馈不写入/append兼容/finish保护；预算实际attempt/存储上限及Degraded计数；GUI/archive/loop及F1earlyhook不退化。最终完整CTest、MH01全量、rawGUI全量、KITTI100；功能完整优先，精度和耗时仅记录，不调参掩盖失跟。
