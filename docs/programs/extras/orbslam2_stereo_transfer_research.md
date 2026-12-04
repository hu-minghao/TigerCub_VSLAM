# ORB-SLAM2 双目机制与迁移依据

研究日期：2026-10-19。使用 `research` skill，只研究官方论文与官方源码；本次未改算法、未运行 benchmark。下文“可借鉴”均是待本项目验证的假设，不是精度承诺。

## 来源与复现方式

- 论文固定到 [ORB-SLAM2 arXiv v2](https://arxiv.org/html/1610.06475v2)，重点 III-A、III-C、III-E、IV-A；该论文说明通用机制，具体阈值以代码与配置为准。
- 源码固定到官方仓库 [commit f2e6f51cdc8d067655d90a78c06261378e07e8f3](https://github.com/raulmur/ORB_SLAM2/commit/f2e6f51cdc8d067655d90a78c06261378e07e8f3)。本地 `/home/huminghao/vslam/ORB_SLAM2` 的 HEAD 为该提交、origin 为 `https://github.com/raulmur/ORB_SLAM2.git`。不宣称已在线核实它是当日远端最新 HEAD。
- 读取本地官方 Git 对象使用 `git -C /home/huminghao/vslam/ORB_SLAM2 show HEAD:src/<file>`，行号来自原始 Git 对象。该目录的 `Optimizer.cc`、`KeyFrameDatabase.cc` 工作树有已有改动，不能拿工作树代表官方提交。在线已交叉核实官方 commit、Tracking、LocalMapping、Optimizer、ORBmatcher 与论文；部分固定路径网页抓取 cache miss，相关细节以本地同一提交对象为依据。

## 1. 双目测量：先选对应，再细化右坐标

`Frame::ComputeStereoMatches` 的过程是：右图 ORB 按行建立候选索引，行容差为 `2×scaleFactor[right_octave]`；候选需满足右点 octave ∈ [left_octave−1, left_octave+1] 及水平视差范围。保留最小 Hamming 距离，要求距离严格小于 `(100+50)/2=75`。这里**不是严格同 octave，也没有最佳/次佳距离比检验**。[Frame.cc:466–552](https://github.com/raulmur/ORB_SLAM2/blob/f2e6f51cdc8d067655d90a78c06261378e07e8f3/src/Frame.cc#L466-L552)，[ORBmatcher 常量](https://github.com/raulmur/ORB_SLAM2/blob/f2e6f51cdc8d067655d90a78c06261378e07e8f3/src/ORBmatcher.cc#L37-L38)。

描述子选出的右点只提供初始横坐标。左右图都在**左点 octave 的图层**取 11×11 patch，右 patch 固定使用左点所在行，在候选横坐标附近水平搜索 −5…+5 个该层像素。每个 patch 都减自身中心像素，然后计算 L1/SAD：

```text
C(k) = Σp |(IL(p) − IL(center)) − (IR(p+k) − IR(center+k))|
```

它消去局部加性亮度偏置，没有均值/方差归一化；源码注释虽然叫 correlation，实际不是 NCC。最优位置落在 ±5 搜索边界就拒绝。用相邻三个代价做抛物线细化：

```text
δ = (C(k−1) − C(k+1)) / (2 × (C(k−1) + C(k+1) − 2C(k)))
uR = scaleFactor × (rounded_initial_uR + k + δ)
z = fx × b / (uL − uR)
```

要求 δ ∈ [−1,1]。所有成功匹配按最小 patch SAD 排序，取下标 `size/2` 的中值，拒绝 SAD **≥ 1.5×1.4×median = 2.1×median** 的匹配，同时清空其右坐标和深度。这是每帧自适应的匹配质量剪枝，不是静态 NCC gate，也不是单点唯一性比值。[Frame.cc:554–639](https://github.com/raulmur/ORB_SLAM2/blob/f2e6f51cdc8d067655d90a78c06261378e07e8f3/src/Frame.cc#L554-L639)。

迁移假设：若现有 LK 给出的右坐标仍有系统性亚像素偏差，可研究“现有候选附近一维视差细化及其质量估计”；其可能收益来自改善深度测量，而不只是减少点数。应先测视差残差/重投影误差与后续存活率，再决定是否实现。直接增加另一个 photometric gate 不能代表复现上述机制。

## 2. 近点策略：保持可用平移约束供应

论文 III-A 用 `z < 40b` 区分近远点；近点的深度可靠且能约束平移与尺度，远点对旋转更有帮助。**代码不是硬编码 40**：`mThDepth = Camera.bf × ThDepth / fx = b × ThDepth`；官方 KITTI00-02 和 EuRoC 示例配置均为 `ThDepth: 35`。[Tracking.cc:134–138](https://github.com/raulmur/ORB_SLAM2/blob/f2e6f51cdc8d067655d90a78c06261378e07e8f3/src/Tracking.cc#L134-L138)，[KITTI 配置](https://github.com/raulmur/ORB_SLAM2/blob/f2e6f51cdc8d067655d90a78c06261378e07e8f3/Examples/Stereo/KITTI00-02.yaml#L30-L31)，[EuRoC 配置](https://github.com/raulmur/ORB_SLAM2/blob/f2e6f51cdc8d067655d90a78c06261378e07e8f3/Examples/Stereo/EuRoC.yaml#L30-L31)。

`NeedNewKeyFrame` 分别统计有效深度近点中：关联地图且非 outlier 的已跟踪近点、其余可补充近点。触发补近点信号的精确条件为 `trackedClose < 100 && nonTrackedClose > 70`。最终插帧还受参考帧匹配比例、`inliers > 15`、LocalMapping 状态、重定位冷却和队列长度等约束；并非近点少于 100 就无条件插帧。[Tracking.cc:977–1061](https://github.com/raulmur/ORB_SLAM2/blob/f2e6f51cdc8d067655d90a78c06261378e07e8f3/src/Tracking.cc#L977-L1061)。

`CreateNewKeyFrame` 按有效双目深度升序扫描，已有可靠地图关联继续计数，无关联/临时点才 `UnprojectStereo` 建图。循环在当前深度已超过近点阈值且计数 `>100` 时结束，因此处理全部近点并在近点不足时继续取较近的远点；源码不是“恰好创建 100 个新点”的限额。[Tracking.cc:1063–1141](https://github.com/raulmur/ORB_SLAM2/blob/f2e6f51cdc8d067655d90a78c06261378e07e8f3/src/Tracking.cc#L1063-L1141)。

迁移假设：应统计“有深度且最终进入位姿优化的近点数、跟踪寿命、补充延迟”，把补点/关键帧时机与平移可观测性联系起来。`z<35b/40b` 是近远分类，不是最大深度裁剪。简单把本项目 `max_depth` 从 65 m 放宽不能增加近点供应；把远点一概删除也会丢失旋转约束。

## 3. 多关键帧建点：比较时序视差与双目视差

`LocalMapping::CreateNewMapPoints` 对双目系统取前 10 个共视邻帧；先要求相邻关键帧相机中心距离至少等于邻帧双目 baseline。两帧未建图的 ORB 经词袋候选和极线约束匹配。`SearchForTriangulation` 的该路径实际用 Hamming 上限 50 和极线检验，不能仅因构造 `ORBmatcher(0.6,false)` 就称存在 0.6 ratio test。[LocalMapping.cc:207–283](https://github.com/raulmur/ORB_SLAM2/blob/f2e6f51cdc8d067655d90a78c06261378e07e8f3/src/LocalMapping.cc#L207-L283)，[ORBmatcher.cc:657–769](https://github.com/raulmur/ORB_SLAM2/blob/f2e6f51cdc8d067655d90a78c06261378e07e8f3/src/ORBmatcher.cc#L657-L769)。

建点先比较跨帧射线夹角与可用双目视差角。如果跨帧视差更好且满足条件，则对 4×4 齐次方程做 SVD 线性三角化；若双目更有利则从相应关键帧反投影；否则拒绝。双目视差角代码是 `cos(2 atan2(b/2,z))`，无双目信息时跨帧分支还要求 `cosParallaxRays < 0.9998`。**注意该提交对两个 stereo 角的计算用 `if … else if`，不是同时计算后任取两者最优；迁移时应重新审设计，不照搬此细节。**[LocalMapping.cc:299–349](https://github.com/raulmur/ORB_SLAM2/blob/f2e6f51cdc8d067655d90a78c06261378e07e8f3/src/LocalMapping.cc#L299-L349)。

新点还必须通过两相机正深度、两帧重投影误差（单目 `5.991×σ²`；双目这里为 `7.8×σ²`）以及距离变化与 octave 比例一致性，随后才增加双帧观测、代表描述子和法向/尺度范围。[LocalMapping.cc:351–447](https://github.com/raulmur/ORB_SLAM2/blob/f2e6f51cdc8d067655d90a78c06261378e07e8f3/src/LocalMapping.cc#L351-L447)。

迁移假设：短双目 baseline 下远点深度不稳定时，可用更长时间 baseline 补充几何信息。其成立前提是可靠关联、足够平移视差、位姿质量和观测管理；不能把“增加视图数量”直接解释为精度收益，也不能在未核对现有多视图实现前称其缺失。

## 4. 地图收益来自观测闭环，而非只保留历史点

近期地图点剔除条件包括：`found/visible < 0.25`；出生至少 2 个关键帧后观测计数不足（双目 `Observations() <= 3`）；经过至少 3 个关键帧且未失败才退出“近期点”检查列表。退出列表本身不删除点。[MapPointCulling](https://github.com/raulmur/ORB_SLAM2/blob/f2e6f51cdc8d067655d90a78c06261378e07e8f3/src/LocalMapping.cc#L170-L205)。这里的观测数并不等于关键帧数：双目观测加 2，单目加 1。[MapPoint.cc:98–109](https://github.com/raulmur/ORB_SLAM2/blob/f2e6f51cdc8d067655d90a78c06261378e07e8f3/src/MapPoint.cc#L98-L109)，[found ratio](https://github.com/raulmur/ORB_SLAM2/blob/f2e6f51cdc8d067655d90a78c06261378e07e8f3/src/MapPoint.cc#L236-L240)。

`SearchInNeighbors` 对前 10 个共视邻帧及部分二阶邻帧双向执行投影匹配和 `Fuse`，补充观测或合并重复地图点，更新代表描述子、法向和共视连接。`Fuse` 检查投影、观察方向、尺度范围、尺度层和重投影，再用描述子判断；重复点保留观测计数较大的对象。[SearchInNeighbors](https://github.com/raulmur/ORB_SLAM2/blob/f2e6f51cdc8d067655d90a78c06261378e07e8f3/src/LocalMapping.cc#L454-L533)，[Fuse](https://github.com/raulmur/ORB_SLAM2/blob/f2e6f51cdc8d067655d90a78c06261378e07e8f3/src/ORBmatcher.cc#L825-L974)。

共视权重来自共享地图点数，优先连接至少共享 15 点的关键帧，若没有达到阈值的候选则连接共享点最多的一帧。它服务于局部邻域选择，不等于一个固定时间窗口。[KeyFrame::UpdateConnections](https://github.com/raulmur/ORB_SLAM2/blob/f2e6f51cdc8d067655d90a78c06261378e07e8f3/src/KeyFrame.cc#L289-L367)。

Local BA 联合优化当前帧及共视关键帧与它们看见的点；看见这些点的其他关键帧保持固定，形成边界约束。初始帧也固定以消除规范自由度。先 Huber 优化 5 次，剔除 χ² 超阈值或负深度边，去鲁棒核后再优化 10 次，最终删除失败观测关联并写回位姿/地图点。[Optimizer.cc:453–550](https://github.com/raulmur/ORB_SLAM2/blob/f2e6f51cdc8d067655d90a78c06261378e07e8f3/src/Optimizer.cc#L453-L550)，[Optimizer.cc:650–780](https://github.com/raulmur/ORB_SLAM2/blob/f2e6f51cdc8d067655d90a78c06261378e07e8f3/src/Optimizer.cc#L650-L780)。

迁移假设：应先核对本项目已有 map、photometric、多视图、BA 模块的启用条件和观测生命周期，再比较缺少的连接；不能简单建议“增加地图/增加 BA”，也不能默认打开相关模式就会改善 1 m RPE。

## 5. PoseOptimization：多轮重分类不是只加一轮最小二乘

每个单目观测误差为 `(uL,vL)`，双目为 `(uL,vL,uR)`；信息矩阵为 `I/σ²_octave`。Huber δ 分别为 `sqrt(5.991)` 和 `sqrt(7.815)`，对归一化平方误差进行 χ² 检查。阈值并非固定像素半径；双目第三维直接保留右图测量。[Optimizer.cc:239–361](https://github.com/raulmur/ORB_SLAM2/blob/f2e6f51cdc8d067655d90a78c06261378e07e8f3/src/Optimizer.cc#L239-L361)。

官方计划最多 4 轮、每轮 10 次迭代，χ² 阈值四轮相同。每轮后扫描全部建好的边，前一轮 outlier 显式重算误差，因此可以重新进入下一轮 inlier 集合。第三轮结束时移除 Huber，第四轮使用上轮筛出的内点进行普通最小二乘；边数少于 10 时提前退出。一个容易遗漏的实现细节：**每轮都重设位姿到传入 `pFrame->mTcw`，只在循环结束才写回，不是直接从上轮位姿继续优化。**[Optimizer.cc:364–450](https://github.com/raulmur/ORB_SLAM2/blob/f2e6f51cdc8d067655d90a78c06261378e07e8f3/src/Optimizer.cc#L364-L450)。

迁移假设：可研究 scale-aware、单/双目一致的误差模型和外点恢复；需要核对本项目是否已有当前右图观测，以及 Ceres 当前残差/噪声模型。此前本项目“final inlier LS 尾轮”已退步，不能把它重新包装为新实验。官方鲁棒调度的存在不能证明该孤立改动有效。

## 6. 指标边界与研究结论

论文 IV-A 表 I 的 KITTI00 平移相对误差为 0.70%，KITTI01 为 1.39%；论文报告 5 次运行中位数，并评价完整 SLAM 系统。KITTI 官方里程计评测使用 100、200、…、800 m 子段；本项目的 **1 m RPE 是不同指标**，不能用论文数字直接承诺当前目标可达。[论文 IV 与 IV-A](https://arxiv.org/html/1610.06475v2#S4)，[KITTI 官方评测规则](https://www.cvlibs.net/datasets/kitti/eval_odometry.php)。

本项目既有实验背景由父任务提供：当前保留 PnP 后对全部原始输入以 2.5 px 重分类；1 m 指标 MH01=1.6357908815%、KITTI00=4.1866184986%；KITTI01 baseline/best 均在 frame 253 失跟。50 px 分桶、final inlier LS 尾轮、静态 NCC gate 三项均已回退。它们不是本次研究重新测得的结果。

确定可借鉴的设计是：双目候选与视差细化分工、以有效近点供应决定补充时机、按视差选择建点来源、以跨帧观测验证和修复地图、以噪声归一化的单/双目残差做鲁棒优化。尚未确定的是各项在本项目当前路径上的净收益和最优次序；没有新实验依据时，不能认为上述任一项能解决 KITTI01 的 frame 253 失跟。

## 本项目映射与优先级（主 Agent 审核）

本节为主 Agent 对当前原目录代码与已归档实验的核查和推论。研究与方案筛选使用 GPT-6.1 Sol；本次没有 C++ 编码任务，没有调用 implementer 开新实验。

| 建议顺序 | 本项目已具备 | 可以验证的具体差异 | 本地落点 |
|---|---|---|---|
| 1：近点健康与关键帧时机 | gap=5 或总观测<250 即选关键帧；GFTT补点；有效深度0.3..65m | 统计几何内点中的近点及可新增近点，再用支持质量驱动选帧；优先改善近点供应，不能只提高关键帧频率 | euroc_pipeline.cpp:160；stereo_frontend.cpp:Add；euroc.h:StereoConfig |
| 2：受限一维亚像素视差 | 双向LK已产生亚像素坐标；另有11×11、6变量亮度/形变refiner，默认关闭 | 围绕可靠LK候选只精修右横坐标，独立比较深度稳定性。它不等同官方ORB描述子前端，不混入全视差唯一性硬筛查 | stereo_frontend.cpp:MatchStereo；stereo_photometric.cpp:Refine |
| 3：噪声/门控一致性 | 三分量投影残差已有；anchor赋经验sqrt-information weight=0.5..2；已恢复全部输入重分类 | 先建立可解释的像素噪声模型，使优化、单/双目内外点判别采用一致归一化口径。当前Inlier使用未加权误差，mono/stereo均用同一像素半径；GFTT没有ORB octave，不能直接抄其level sigma或称已有weight是标定好的sigma | stereo_optimizer.cpp:Projection/Inlier/OptimizePose；stereo_anchor.cpp:Align；euroc.h:Observation |
| 4：共视地图与局部BA（单独架构设计） | RecentMapTracker可补历史观测，默认关闭；已有ORB历史重定位、MapFusion和Retriangulate实验模块 | 更完整的可见/找到统计、地图点验证与参考帧回退，按共视关系选局部BA节点，持续维护跨帧关联；不能作为“新增一个local-map开关”或简单再加BA | stereo_local_map.cpp；stereo_relocalization.cpp；stereo_map_fusion.cpp；stereo_triangulation.cpp；stereo_optimizer.cpp:Bundle |

### 已具备能力和限制的具体证据

- [MatchStereo](../../../src/extras/vslam_keyframe_localization/stereo_frontend.cpp#L46) 做双向LK、光度误差<20、回环<0.5px、竖向差<0.8px、视差0.8..180px；[Add](../../../src/extras/vslam_keyframe_localization/stereo_frontend.cpp#L77)只对新点接受0.3..65m深度。`z=fx*b/d`、`σz≈z²*σd/(fx*b)` 表明远点深度对视差噪声敏感。KITTI00的fx*b约386.145 px·m，因此当前深度上限65m相当于下限约5.94px视差，而180px视差上限也使新点深度下限约2.15m。这是代码与固定标定推导出的有效范围，**不是KITTI01失跟原因的证据**。此前只放宽65m上限的实验也失败过，不能重复包装成近点策略。
- [关键帧条件](../../../src/extras/vslam_keyframe_localization/euroc_pipeline.cpp#L160)没有显式区分近远支持；ORB的35b/40b是分类尺度，不应当作统一新裁剪门限，也不应无验证复制100/70计数。
- [位姿入口](../../../src/extras/vslam_keyframe_localization/euroc_pipeline.cpp#L132)先Track，失败后Recover，再失败直接抛异常；[local_map.Refine](../../../src/extras/vslam_keyframe_localization/euroc_pipeline.cpp#L156)位于成功跟踪之后。已有RecentMapTracker只缓存4s、使用0.3..4s共视帧、最多尝试3帧。其开关不能保证挽救初始Track和Recover都失败的帧。ORB式参考关键帧回退可作为另外设计的恢复阶段，**要先获取可信位姿种子再局部投影匹配，不能只是把现有Refine调用机械提前**。
- [Bundle](../../../src/extras/vslam_keyframe_localization/stereo_optimizer.cpp#L168)优化最近时间窗口关键帧及选中点，历史观察关键帧固定提供约束；当前不是完全没有地图BA，区别是邻域选取、地图点生命周期及关联修复。共视窗可能更适合几何支持，但仍须可靠连接和坐标锚定。
- [当前Inlier](../../../src/extras/vslam_keyframe_localization/stereo_optimizer.cpp#L59)用未加权像素平方和判别，[Projection](../../../src/extras/vslam_keyframe_localization/stereo_optimizer.cpp#L38)则乘feature.weight。若引入χ²检验，前提应是定义Σ后用eᵀΣ⁻¹e、按有效维数2/3判别，而不是把经验weight直接当作已标定噪声或只换阈值数字。

### 避免重复无效实验

本轮以前已保留全部输入重分类，并非ORB的外点恢复机制完全缺失。50px分桶、最终BA无核尾轮、静态NCC唯一峰门控三项完整双集实验均未满足保留条件。不要再把它们作为首次ORB借鉴。现有[历史调研](keyframe_accuracy_research.md)也记录过近期地图补观测、全帧BA与光度模块的MH实验；这些结果不是当前双集基线上的新实验或独立泛化结论。

### 下一批可单独验证的首项

建议先做近点支持/视差/重投影残差的只读诊断，再决定是否用“近点支持驱动关键帧时机”作为新批第一个单因素。诊断应区分：总候选、有效双目、最终几何内点、已有近点、可新增近点、跟踪寿命；低近点数若来自场景本身，不应靠无效插帧强补。当前gap已较短，不能预设插更多帧更准。

如进入实施，先由主 Agent 明确数学与范围，再让 implementer GPT-6 Luna 编码、跑format/check/build/106回归和固定完整MH01/KITTI00 1m评价，主Agent审核。真实标准仍是双集平移不退且至少一项有效改善，GT仅评价、原始标定/评价器不动；耗时无上限。新假设需与前批失败因素明确不同，不保证达到0.5%。KITTI01已被用过作为独立验证，若针对其失跟设计改动，下一批应另选未使用序列作最终独立验证。本次没有启动上述新批。
