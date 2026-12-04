# SOFT-SLAM / SOFT2 原论文与本项目迁移研究

研究日期：2026-10-20。使用 research 技能，由主 Agent 派出的后台研究 Agent 完成；不再派子 Agent。只读原论文、当前相关源码及既有研究；未修改 C++、标定、评价、测试或实验脚本，未安装依赖、运行 benchmark，也未查看独立 V1_01 的算法结果。文中“假设”是本项目待验证的设计推论，最终选择由主 Agent 决定，不代表已实施或已获得收益。

## 来源身份与引用约定

页码均指 **PDF 从1开始的物理页码**；S1 的文内页码与此相同，S2 使用物理页码定位。`pdftotext -layout` 保留 form-feed 页界，临时文本为 `/tmp/soft_slam_pages_261020.txt`、`/tmp/soft2_pages_261020.txt`，没有依靠二手解读推断论文公式。

| 标识/文件 | SHA256 | 身份与去重结论 |
|---|---|---|
| S1：[soft_slam.pdf](/home/huminghao/paper/soft_slam.pdf) | `551a6d7dcda8d17fde065c2fd1e89d14d8e420149d4a3093ed1e328b48f94b81` | 18页，Cvišić、Ćesić、Marković、Petrović，SOFT-SLAM: Computationally efficient stereo visual simultaneous localization and mapping for autonomous unmanned aerial vehicles；DOI `10.1002/rob.21762`。题名、作者及接收日期2017见p.1。 |
| S2：[soft2.pdf](/home/huminghao/paper/soft2.pdf) | `076ef27f89abbc493249dfa60caf469cd9ce5f5c2cc21db78fd0503890379be4` | 16页，Cvišić、Marković、Petrović，SOFT2: Stereo Visual Odometry for Road Vehicles based on a Point-to-Epipolar-Line Metric；题名/作者见p.1。 |
| 旧 `2022-cvisic-soft2-tro.pdf` | `076ef27f89abbc493249dfa60caf469cd9ce5f5c2cc21db78fd0503890379be4` | 与S2**逐字节相同**，不是另一篇新论文；本次只提取S2一份。 |
| 旧 `2022-cvisic-calib-ras.pdf` | `da1338f5ab9197af846acde094c5025528f2a71161174d8dbd244c9b5340a0e5` | 14页，是 Enhanced calibration of camera setups for high-performance visual odometry；只读首页确认身份，不把其标定研究误当S1。 |

除两份原PDF外，仅核对 [KITTI官方评价规则](https://www.cvlibs.net/datasets/kitti/eval_odometry.php)（2026-10-20访问），用于100–800m指标边界；不引用当前榜单排名来证明本项目能力。用户提供的解读页没有作为本文方法/公式/指标的一次证据。

## 1. 两篇论文解决的问题不同

**SOFT-SLAM是“SOFT里程计 + 独立姿态图建图/回环 + 控制输出融合”。** 两线程只通过队列和 map→odometry 修正关联：里程计不等待图优化，图顶点是位姿，点不作为图优化变量；稠密 stereo/Octomap 用于避障，不参与定位估计。不能把其中稠密地图归因为里程计精度来源。[S1 p.4 §3、Fig.1；p.5 §3](/home/huminghao/paper/soft_slam.pdf#page=4)

**SOFT2是汽车纯里程计，明确没有建图和回环。** 它尽量先用单左相机确定旋转与平移方向，再用右相机恢复米制尺度和外参旋转，最后使用左图时间窗极线约束；设计假设平台不能纯旋转。作者明确指出近纯旋转、手持/航空场景不预期表现良好。因此不能预设其完整后端同时适用于MH01无人机与KITTI汽车，也不能把“SOFT2回环/全局图优化”当作原文贡献。[S2 p.2 §I；p.3 §II–III；p.15 §VII](/home/huminghao/paper/soft2.pdf#page=15)

## 2. SOFT-SLAM：四图匹配、初始锚与解耦估计

### 2.1 四图环形匹配不是两次双向检查

特征来自图像梯度上的 corner/blob mask 与非极大值抑制，使用梯度 patch SAD，并根据预测位置距离加权。完整匹配环依次为：

```text
L(k−1) → R(k−1) → R(k) → L(k) → L(k−1)
```

最终返回初始特征才保留；先闭环，再用矩形 patch NCC 排除低分幸存点。论文的 NCC 是后置质量门控，不是仅凭单个左右 patch 最佳/次佳峰值判唯一性。无IMU时匹配预测采用恒速；有IMU时利用其预测缩小搜索域。[S1 p.4 §3；p.5 §4.1](/home/huminghao/paper/soft_slam.pdf#page=5)

本项目现有 `StereoFrontend::Track` 是 `L(k−1)↔L(k)` 双向LK，`MatchStereo` 是 `L(k)↔R(k)` 双向LK；它们没有独立的 `R(k−1)↔R(k)` 时间边，因而不能等价为四图环形约束。现有 `right_y` 虽保存实际右图纵坐标，但在 `Observation` 中明确只作显示，优化器 stereo 残差仍为 `(uL,vL,uR)`。四图时间匹配若要用旧右图起点，必须确认真实右点坐标的来源，不能把显示字段悄悄变成新的后端观测。[stereo_frontend.cpp:20](/home/huminghao/vslam/learn_vslam/src/extras/vslam_keyframe_localization/stereo_frontend.cpp:20)、[MatchStereo:46](/home/huminghao/vslam/learn_vslam/src/extras/vslam_keyframe_localization/stereo_frontend.cpp:46)、[Observation](/home/huminghao/vslam/learn_vslam/src/extras/vslam_keyframe_localization/euroc.h:32)

### 2.2 “追踪很久”与“保持初始外观”是两个条件

论文为每个特征保存唯一ID、age、当前亚像素位置、强度、类别和**初始descriptor**。逐帧匹配是相邻时间关系，亚像素refinement却始终参照首次外观；作者采用抛物线拟合，并传递已细化的浮点位置。更新descriptor虽然能延长寿命，却可能不断偏离同一真实点；初始锚严格保留会较早失去部分track，但减少渐进漂移。[S1 p.5–6 §4.1、Fig.2](/home/huminghao/paper/soft_slam.pdf#page=6)

作者也明确反对把长寿点自动当作无偏：视角变化可使旧点存在偏差，前景/背景线条交叉甚至可能产生没有固定真实3D点的强角点。S1讨论了按预测pose扭曲初始patch，但认为常见的“法线朝向相机”假设会引入随age增长的误差；这与后来SOFT2显式处理不同平面法线的动机相关。[S1 p.6 §4.1](/home/huminghao/paper/soft_slam.pdf#page=6)、[S2 p.7 §V-A](/home/huminghao/paper/soft2.pdf#page=7)

本项目已不是只有逐帧LK：`AnchorPatchTracker::Remember/Align` 缓存11×11 host patch，以host pose和点深度做正面平面warp，再优化2D中心与仿射亮度；但host在40帧后可以刷新，失去当前观测的ID会从缓存移除。这既不是永久首次外观，也不是SOFT2的ground/non-ground多假设。GUI的 `FeatureHistory::Update` 虽显示age，却未提供估计器的birth/quality生命周期策略。先前40→20刷新、Schur权重与精确bilinear Jacobian均已失败，不再作为本文新实验。[stereo_anchor.cpp:21](/home/huminghao/vslam/learn_vslam/src/extras/vslam_keyframe_localization/stereo_anchor.cpp:21)、[Align:46](/home/huminghao/vslam/learn_vslam/src/extras/vslam_keyframe_localization/stereo_anchor.cpp:46)、[runtime_data.cpp:55](/home/huminghao/vslam/learn_vslam/src/extras/vslam_keyframe_localization/runtime_data.cpp:55)

### 2.3 新旧点平衡不是无限偏好老点，也不等于加一个bucket

S1在50×50 bucket内区分corner max/min、blob max/min四类。式(1)的排序规则是：age相等，或任一点age超过 `a_th` 时比较强度；age不同且都未超过阈值时偏好较老者；再从四类依次选点。这样老点只在有限age范围获优先权，之后必须足够强才能继续入选，让强新点可以进入。作者同时主张远近点、空间和时间多样性，但式(1)本身不是按一个深度阈值强制近远配额。[S1 p.6–7 §4.1、式(1)](/home/huminghao/paper/soft_slam.pdf#page=7)

本项目保留所有成功track，`Add`只在剩余数量不足时，用现有点周围9px mask挑新GFTT点；`StereoKeyframeInserter`的R1通过“已跟踪近点<100且试Add新增近点>70”提前KF，改善供应时机。二者没有显式的age/strength分层选择，R1也不等于S1的特征类别轮选。另一方面，uniform50px桶已经失败，不能因为S1出现相同bucket大小就再做一次，并称为完整SOFT选择策略。[Add:77](/home/huminghao/vslam/learn_vslam/src/extras/vslam_keyframe_localization/stereo_frontend.cpp:77)、[ShouldInsert:17](/home/huminghao/vslam/learn_vslam/src/extras/vslam_keyframe_localization/stereo_keyframe.cpp:17)

S1最终平移代价的点权重为 `w_i=w_lens·w_age`，其中 `w_lens=(|u_i−c_u|/|c_u|+p_lens)⁻¹`、`w_age=1+log(age_i+1)`，见式(13)–(14)。这是作者的经验权重，不是标定协方差；本项目 `Observation.weight` 乘在残差上、进入平方后是weight²，不能把论文w直接复制而不核对平方根约定。鉴于本项目已有失败的anchor权重试验，本文不把单换该权重列为新假设。[S1 p.8 §4.2、式(13)–(14)](/home/huminghao/paper/soft_slam.pdf#page=8)、[Projection:34](/home/huminghao/vslam/learn_vslam/src/extras/vslam_keyframe_localization/stereo_optimizer.cpp:34)

### 2.4 无IMU的旋转/平移解耦

纯视觉流程先对左图两时刻做five-point RANSAC求相对R，再固定该R，用前一帧双目三角化点到当前左右图的重投影解米制t。单点可生成一个t假设，最大内点集胜出后对t做完整Gauss–Newton：

```text
min_t Σ_i w_i (‖xLi−πL(Xi;R,t)‖² + ‖xRi−πR(Xi;R,t)‖²)
```

这是S1式(12)–(13)的结构，不是SOFT2的全2D估计。S1还用最多三个历史跨度重复估R，并由先前相对运动换成当前一步R后SLERP融合，见式(5)–(10)；它融合不同跨度的图像几何估计，不应与控制输出低通混淆。S1在p.7还报告其一次“对five-point最佳假设用更多内点再精化”的尝试反而增加平均误差；这与SOFT2后来采用不同迭代E方法的结论必须分别归因。[S1 p.7–8 §4.2、Fig.3、式(2)–(14)](/home/huminghao/paper/soft_slam.pdf#page=7)

有IMU版本以gyro辅助旋转/匹配及外点拒绝，最后同时精化R与t；因此“SOFT永远固定视觉旋转只解t”只适用于其无IMU分支，不能概括EuRoC惯性实验。[S1 p.8–9 §4.3、Fig.4](/home/huminghao/paper/soft_slam.pdf#page=9)

本项目 `StereoOptimizer::Track` 从地图3D点与当前2D点做EPNP RANSAC，然后两轮6DoF Ceres优化与原输入重分类，R会受地图点深度影响；无左图essential-first分支。当前恒速pose不直接作为PnP extrinsic guess使用。后续Bundle/Joint均是几何重投影BA，不是S1的fixed-R translation，也不是S2极线BA。[Track:108](/home/huminghao/vslam/learn_vslam/src/extras/vslam_keyframe_localization/stereo_optimizer.cpp:108)、[Bundle:157](/home/huminghao/vslam/learn_vslam/src/extras/vslam_keyframe_localization/stereo_optimizer.cpp:157)

## 3. SOFT2真正新增了什么

### 3.1 左图全内点、对称点到极线代价

S2先用five-point RANSAC选dominant内点集，再用全内点迭代估计5变量E：3个旋转参数、2个单位平移方向参数。式(7)定义有符号点线距离 `d(x,l)=lᵀx/√(l₁²+l₂²)`；式(8)–(9)最小化两个时间方向的距离平方和：

```text
min_ξ ½ Σ_i [d(x_i,E(ξ)ᵀx′_i)² + d(x′_i,E(ξ)x_i)²]
```

不三角化Xi，没有3D点优化变量。作者认为前向车行时径向畸变/模糊常沿极线，垂线距离对其更稳健；这是与汽车运动假设相关的机制，不能扩展成对任意图像噪声或MH01视角都更准确的保证。[S2 p.4 §III；p.5 §IV-A、式(6)–(9)](/home/huminghao/paper/soft2.pdf#page=5)

坐标约定必须重新推导：S2背景式(2)–(3)写 `E=[t]×R`，参数化式(6)写 `E=R[t̂]×`。两种顺序下t的参考坐标需一致，不能把符号原样塞进本项目world→camera变换；也不能把essential残差与pixel fundamental残差混用。本项目派生公式/测试应从明确的 `X_current=R·X_previous+t` 出发，使用 `E=[t]×R` 及相应归一化射线，若用pixel坐标则显式 `F=K⁻ᵀEK⁻¹`；后一句为本项目几何推导，不是原文额外实验结论。[S2 p.2 §II、式(2)–(3)；p.5 式(6)](/home/huminghao/paper/soft2.pdf#page=2)

### 3.2 右图只补尺度及外参旋转

固定前一步的左相机R与t̂，联合求正米制尺度s和右相机外参旋转ζ；baseline向量b及左相机固定。约束来自 `(R_now,L_prev)`、`(L_now,R_prev)`、`(R_now,R_prev)` 三组跨相机/跨时间点线代价，变换通过已知stereo与未知motion的SE(3)连乘生成，见式(10)–(12)。假设一对相邻时刻之间右外参旋转不变，但可逐step更新；并不在线恢复任意baseline/内参变化。作者指出固定baseline/内参初始误差仍可造成持续尺度误差。[S2 p.5–6 §IV-B、Fig.3、式(10)–(12)；p.12 §VI-B](/home/huminghao/paper/soft2.pdf#page=5)

这条完整路径当前缺失。它需要把右图观测及变化外参传入motion残差，而本项目固定整流、`z=fx·b/disparity`、右图仅u残差及后续BA全部假定固定stereo几何。仅开放三个标定变量，而其他建图/BA仍用旧模型，会使状态不一致；若真研究它，必须另立架构方案。它也超出当前原标定冻结的单因素范围，本文不推荐偷偷改入输入标定。[euroc.h:Camera/Observation](/home/huminghao/vslam/learn_vslam/src/extras/vslam_keyframe_localization/euroc.h:17)、[stereo_frontend.cpp:94](/home/huminghao/vslam/learn_vslam/src/extras/vslam_keyframe_localization/stereo_frontend.cpp:94)、[stereo_optimizer.cpp:47](/home/huminghao/vslam/learn_vslam/src/extras/vslam_keyframe_localization/stereo_optimizer.cpp:47)

### 3.3 极线时间窗BA不是加大原3D BA窗口

S2在左图N帧窗口里优化相邻运动的5参数essential状态及相邻相对尺度，非相邻帧关系由SE(3)连乘产生。以三帧为例，两个相邻E共10参数，加一个相对尺度为11参数；一般为 `5(N−1)+N−2`。相邻运动之外的E13/E24等提供额外点线约束，但不是独立自由边；通过固定第一段平移单位长度确定窗口整体尺度规范。[S2 p.6 §IV-C、Fig.4、式(13)–(15)](/home/huminghao/paper/soft2.pdf#page=6)

实现每N帧做一次，比较原里程计段与极线BA段的累计SE(3)差，仅修正当前输出，不重写全部历史pose；作者明确该BA主要校正旋转和方向，不恢复绝对尺度。实验主设置N=3。它不是简单的指数滤波，也不是本项目时间窗KF+3D点的Bundle；当前R7 ba-window20及R8 local iteration预案不等于已在研究SOFT2极线BA。[S2 p.6 §IV-C；p.10 §VI](/home/huminghao/paper/soft2.pdf#page=10)、[Bundle:157](/home/huminghao/vslam/learn_vslam/src/extras/vslam_keyframe_localization/stereo_optimizer.cpp:157)

### 3.4 MHPC：保留多个匹配解释，再用时序视图消歧

SOFT2的MHPC针对低纹理、自相似、近地面patch的透视变化：为每个当前左图corner生成**地面法线**与**朝向相机法线**两个外观假设。地面假设通过ray-plane交点形成warp；普通假设在stereo尚无disparity时先直接复制patch，获得候选视差后再用正面平面warp预测旧视图。文中使用9×9预测patch。[S2 p.7–8 §V-A/B、Algorithm 1](/home/huminghao/paper/soft2.pdf#page=8)

它不是“取最大NCC再加唯一性阈值”：沿当前右图极线计算候选NCC，按分数排序，从相邻score中找明显断层；若前10候选仍无断层则拒绝，否则保留断层前的k个假设。每个假设再去 `L_prev` 和 `R_prev` 的预测位置局部找最大NCC，三个NCC都需过门限，最后按 `C_stereo+C_left_prev+C_right_prev` 总分选出一个解释。作者给出的门限经验区间0.7–0.8只说明其实现，不是本项目预先选定新阈值。错视差会导致时序预测错位，因而能被两张旧图的分数压低。匹配后以相邻NCC抛物线求亚像素，并保持浮点传递。[S2 p.8 §V-B、Algorithm 1第9–30行](/home/huminghao/paper/soft2.pdf#page=8)

地面估计依赖已估左图R、t̂，利用平面homography `H=R−t n̂ᵀ/d`；固定motion后只估法线2参数及距离1参数，以3点RANSAC及全内点优化式(18)完成，随后由motion尺度恢复米制d。该符号与平面所在坐标系、法线朝向绑定，迁移须重新推导。它不是使用GT地面、固定车高或把3D点直接当无噪声地面；MH01也不能无条件假设公路平面。[S2 p.9–10 §V-C、式(16)–(18)](/home/huminghao/paper/soft2.pdf#page=9)

## 4. 回环、图优化及输出融合的边界

S1回环先按当前估计pose的radius/angle选候选，再按四类feature histogram SAD选n个近候选；对候选使用四图匹配/NCC、三点RANSAC、内点数量和精化后的link距离检查。使用LM/g2o优化pose图，边协方差采用相对运动大小乘经验比例因子的启发式，不是严格已标定噪声。临时keyframe仅用于本轮闭环，图优化后删除；无BoW全局检索。[S1 p.9–11 §5.1–5.2、Fig.6/8](/home/huminghao/paper/soft_slam.pdf#page=11)

本项目 `HistoricalLoopMatcher::Find` 同样依赖附近pose候选，但使用历史LK/patch/stereo/PnP验证；`HistoricalMapClosure::Process` 先融合观测/点，再可选触发独立SE3图；图校正更新全部KF、普通帧、hosted点，随后同步alias与relocalizer缓存，再继续视觉BA。这是**与地图耦合的在线校正**，不是S1独立odometry/map坐标系的同一架构。新增 `--pose-graph` 已存在，缺的不是“再加一个图开关”；它默认关闭且完整MH有退步、KI无触发是父任务已提供的实验结论，不能借论文替其翻案。[stereo_loop.cpp:163](/home/huminghao/vslam/learn_vslam/src/extras/vslam_keyframe_localization/stereo_loop.cpp:163)、[stereo_loop_closure.cpp:19](/home/huminghao/vslam/learn_vslam/src/extras/vslam_keyframe_localization/stereo_loop_closure.cpp:19)、[euroc_pipeline.cpp:206](/home/huminghao/vslam/learn_vslam/src/extras/vslam_keyframe_localization/euroc_pipeline.cpp:206)

S1的指数融合是给真实飞行控制避免瞬时位姿跳变：map→odometry修正与odometry→base组合后，再对map→base输出做低通；平移式(16)为 `t_out,k=t_out,k−1+α(t_corrected,k−t_out,k−1)`，文中α=0.05，旋转文字说明使用quaternion SLERP。作者明确offline KITTI最终结果不受这项控制滤波影响；式(15)的旋转矩阵幂排版不在本文转抄成实现。不能把低通后的trajectory换成正式输出，藉此降低短距离RPE。S2的几何极线BA与这项控制接口滤波也不同。[S1 p.9 §4.4、式(15)–(16)](/home/huminghao/paper/soft_slam.pdf#page=9)

## 5. 指标和消融必须按原条件读取

| 原始结果 | 原文位置 | 不应推出的结论 |
|---|---|---|
| S2 online KITTI：0.53% / 0.0009deg/m | [S2 p.11 §VI-B](/home/huminghao/paper/soft2.pdf#page=11) | 同页明确online榜单采用另篇作者标定；本文主体结果采用默认标定。不能说仅换SOFT2后端、保持原标定就复现该数值。 |
| S2默认标定KITTI训练00：0.65% / 0.29deg/100m；11训练集均值0.71% / 0.24deg/100m | [S2 p.12 Table II](/home/huminghao/paper/soft2.pdf#page=12) | 训练集、online测试集不是一组样本；rotation表单位deg/100m，不要抄成deg/m。不是本项目1m门限。 |
| KITTI-360消融均值：VO 0.461%，VO+MHPC 0.427%，VO+MHPC+BA3 0.392% | [S2 p.11 Table I](/home/huminghao/paper/soft2.pdf#page=11) | VO已含新的E/scale/extrinsics，只是配旧SOFT matcher，不是本项目PnP baseline；不能把全部差值归因某一单独matcher。 |
| 同一消融序列00：0.305%→0.332%→0.294%；序列04：0.437%→0.493%→0.453% | [S2 p.11 Table I](/home/huminghao/paper/soft2.pdf#page=11) | MHPC/BA不是逐序列必然nonworse，论文平均提升不足以通过本项目双集守卫。 |

S2比较其他系统时关闭其回环；KITTI-360因参考缺段跳过缺GT端点段，并从可用GT开始；其他部分数据集用ATE、部分Oxford轨迹人工选择区段。它们是作者各数据集实验协议，不能迁入本项目“完整输入全部固定段、GT只评价”的验收。[S2 p.10 §VI、VI-A](/home/huminghao/paper/soft2.pdf#page=10)

官方KITTI里程计评价对100、200、…、800m子段平均误差排序；官方也说明2013年改变短段评价长度与GPS/OXTS小段噪声有关。此处只解释尺度不同，不据此更改、放宽或否定用户固定1m协议。[KITTI官方评价说明](https://www.cvlibs.net/datasets/kitti/eval_odometry.php)

## 6. 三个真正不同的可测试迁移假设

以下数学为按原机制提出的**本项目派生假设**，不是论文在本代码上的测量结果。三项彼此独立，不应一次开启；保留R1、1200 features、固定标定/评价/全部端点，并冻结主 Agent 最终选择的R5/R7配置后再比较。R5当前best MH1.5738915563%、KI4.1102526068%为父任务上下文，不是本研究新跑；R6 features2000已拒绝，R7尚在运行，本文未读取其结果，R8只是计划。

### H1：四图右时间边闭合，发现两条pairwise cycle无法发现的错关联

**可证伪主张。** 现有左时间和当前stereo双向检查仍可能各自自洽，却组合成错误四视图对应。加入独立右时间路径后，在不改变既有亚像素算法、NCC阈值或pose优化的条件下，能减少这类不一致，并且不因近点供应枯竭损害完整双集RPE。依据是S1的四环，不是静态NCC uniquepeak。[S1 p.5 §4.1](/home/huminghao/paper/soft_slam.pdf#page=5)

**机制。** 对同时有可靠前/当前stereo的track，比较两条到R_current的路径：

```text
rA = M(Lcurrent→Rcurrent)(M(Lprev→Lcurrent)(lprev))
rB = M(Rprev→Rcurrent)(M(Lprev→Rprev)(lprev))
e_commute = ‖rA−rB‖
```

必要时沿Rcurrent→Lcurrent→Lprev闭合回原点。这里M是实际独立图像匹配，不是由当前3D点投影生成一个“肯定一致”的答案。错误纹理可能使整个环共同闭错，所以闭合是额外可观测约束，不是正确对应的证明。无旧stereo/单目track先保持原分支，不把额外检查变成无条件全删点。

**落点/范围。** `stereo_frontend.cpp:Track/MatchStereo`、`euroc_pipeline.cpp:145–168`；宜新增小模块 `stereo_cycle_matcher.h/.cpp` 保存/接收前右图及上一帧真实右匹配坐标，仅在frame进入pose优化前修改其候选集。预计5–7文件、约200–350生产行加独立测试；不改后端3D点/损失，不改Add/R1。`right_y`目前的display-only契约需明确保留，额外matcher数据优先独立类型，不能静默改其语义。

**先验验证与风险。** 合成四视图应覆盖已知非共轴运动、重复纹理、遮挡、右时间失配、ID保持和mono回退；应记录四环可用率、拒绝点深度/近点占比、PnP内点与连续寿命。若只降低观测数但没有减少几何错误、或导致R1异常补点/失跟，则否定。现有pairwise LK已经很严，额外门控收益可能为零；不能靠事后扫门限直到双集变好。

### H2：左图2D先估R，再固定R解地图米制t，隔离深度误差对旋转的污染

**可证伪主张。** 在有充分平移视差的片段，rotation-only部分由同ID左图像对的2D几何产生，比地图3D驱动的EPNP R更不易受双目深度偏差影响；固定R后保留原stereo重投影求t，能提高短距离平移精度。依据S1纯视觉分支与S2“尽量晚用右相机”的原则；这里有意不同时开放scale/extrinsic，不宣称完整SOFT2。[S1 p.7–8 §4.2、式(12)–(13)](/home/huminghao/paper/soft_slam.pdf#page=8)、[S2 p.5 §IV-A/B](/home/huminghao/paper/soft2.pdf#page=5)

**机制。** 使用规范化左图对应点，选E的有效R/方向解；`R_current=R_relative·R_previous`。之后只优化当前world→camera的3维translation，代价继续使用当前地图点及既有 `(uL,vL,uR)` 重投影/Huber；地图尺度仍由原固定stereo维护。相对于S1的“前帧双目点云”，保留项目当前地图点是受限迁移，需明确标注。直接只把R作一次PnP初值没有意义：当前EPNP useExtrinsicGuess=false，后续6DoF仍会改R；实验分支必须实际固定R才能验证解耦假设。

**落点/范围。** 新 `stereo_decoupled_pose.h/.cpp` 承担左图配对、E候选/退化判别及translation-only解算；`euroc_pipeline.cpp`在正常Track入口传入previous frame/当前候选；`stereo_optimizer.cpp`仅增加有明确定义的固定R入口，保留Recover/原Track回退。预计6–8文件、约300–450生产行及合成测试，必要拆类保持每cpp<500。最初单因素不加入S1多跨度SLERP、S2在线外参或极线BA，不改最终视觉BA，以观察在线与final两阶段差别。

**先验验证与风险。** 必须通过独立R/t真值合成测试：深度受扰但2D正确、非共轴运动、translation尺度、错误E分解、平面/远景、纯旋转和近静止回退。退化依据只能来自图像视差、cheirality和几何条件，不可用GT或序列名。纯旋转时essential方向不可辨识，MH01风险显著；错误R固定后会把偏差转移给t。失败不提交候选状态；原路径回退次数必须报告，不能靠只在好片段启用而隐瞒适用率。后续global BA可能抹去或放大在线收益，所以两个阶段都要测。

### H3：MHPC多候选 + 平面外观预测 + 双旧图联合评分，恢复被单峰策略误杀的近地面点

**可证伪主张。** 对自相似近地面纹理，正确stereo匹配未必有最高单图NCC；暂时保留多个视差/平面解释，再由两张旧图的几何预测与NCC总分选择，可增加可靠近点，而非简单收紧门限。依据S2 Algorithm 1；它与失败静态NCCuniquepeak、R4 hard y=left_y三参数refiner有本质差别。[S2 p.7–9 §V-A/B、Algorithm 1](/home/huminghao/paper/soft2.pdf#page=8)

**机制。** 首先需要无GT的可靠motion预测与plane估计；对ground/non-ground两种normal产生warped patch，再保留多条stereo视差候选。对每个候选j求 `C_j=C_stereo,j+C_Lprev,j+C_Rprev,j`，各项先通过自身合法性检查，最终选真实四视图支持最强者。该sum是S2候选解释选择，不是新增地图残差权重。若移除多候选和旧右图评分、只留NCC门槛或一维右坐标优化，就不再是此假设。

**落点/范围。** 预计独立 `stereo_plane_tracker.*` 与 `stereo_mhpc_matcher.*`，接 `StereoFrontend::MatchStereo`/Add及pipeline的预测motion；按S2式(17)–(18)估homography平面，避免把现有不确定地图点拟合误当其无深度估计。至少8–12文件、约600–1000生产行并拆分每cpp<500；另需plane法线/距离状态、候选数据、先验失效与cache生命周期测试。当前fronto-parallel anchor warp与photometric stereo refiner可复用采样/图像工具思想，不能直接等同此matcher。

**先验验证与风险。** 用合成倾斜纹理平面及重复图案证明“单NCC错、三视图合计对”的例子，再测错误平面、近水平射线、台阶/坡面、车辆/遮挡及无地面场景应安全回退。pose预测依赖与matcher构成反馈环，plane错可批量制造相关外点；MH01没有车载地面先验，11cm baseline也未必有相同收益。因此这是较大架构候选，不应成为下一轮一次堆入的“SOFT开关”。若主 Agent 选择它，应先验证plane/多候选机制，再以一个完整matcher因素验双集，不能把新增bucket/参数扫动夹在其中。

## 7. 不重新包装已有失败项，保留可解释验收

| 已有因素/机制 | 本文处理 |
|---|---|
| uniform50px分桶；features2000 | 已失败/回退，不重新推荐为“SOFT特征管理”；完整age/class策略与其不同，但本文未选为单独实验。 |
| 去Huber LS尾轮；anchor Schur权重、精确bilinear Jacobian | 不借论文“全优化/权重”换名重做。 |
| 静态NCC uniquepeak；R4固定右行3参数光度refinement | H1引入缺失右时间边；H3需要保留多个解释及plane/两旧图评分。不能删去关键差异后冒充新假设。 |
| anchor刷新40→20 | 不继续调刷新周期；原初锚/age-bias权衡作为诊断内容，不预设更长寿就更好。 |
| 现有pose-near回环及opt-in SE3图 | S1本身也依赖pose-near，不支持“换SOFT候选便自然获得全局BoW”；S2没有回环。 |
| R7更大KF BA窗、R8更多局部迭代 | 原几何BA因素，和S2极线状态/相对尺度时间窗不是同一种算法；研究不干扰当前运行。 |

若选择实施，先冻结当时best配置、写明数学/退化/数据生命周期，再逐项设计相关测试及按项目format→format-check→build→相关/完整回归。实测必须保留同一标定、完整MH01/KITTI00输入与全部固定1m片段，无GT进入估计、无尺度拟合/输出平滑/补帧；双集均不退且至少一真实改善，小收益按既有重复规则。新V101仅在最终冻结后验证，不能在方案选择阶段查看其算法结果。本文没有足够证据承诺任何一项能把当前约1.57%/4.11%降到0.5%以下；原论文也没有给本项目相同固定1m协议的可转移保证。
