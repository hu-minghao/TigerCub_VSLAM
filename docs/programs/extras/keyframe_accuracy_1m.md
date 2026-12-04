# MH_01_easy：固定 1 m 精度优化实验

> 本文保留历史实验及其启动参数。当前双目建图入口和词典配置见[异步回环](async_stereo_loop.md)。

本轮目标：完整输出所有 3682 帧；全部有效 1 m 片段的平移 RPE RMSE 小于
**0.5%**，旋转 RPE RMSE 小于 **0.001°/m**。截至本轮已完成的纯视觉和惯性实验，**尚未达标**。
默认纯双目采用锚帧对齐；闭环与地图融合扩展已完成完整对照，结果见文末。历史的固定 1 s 指标不能代替本轮验收。

后续的数值诊断、独立 ORB-SLAM3 对照、静止约束、自标定与光度优化见
[调研与实验记录](keyframe_accuracy_research.md)。

## 固定评价协议

1. 官方参考从机体坐标转换到物理左相机 cam0，使用官方相机外参。
2. 将参考采样到所有共同覆盖的图像时间戳：位置线性插值，姿态 SO(3) SLERP。
3. 在这些相机位置上累计折线路程。每个图像时刻均作为起点，寻找恰好前进 1 m 的终点。
4. 终点通常落在两帧之间；估计和参考使用相同插值比例，位置线性插值，姿态 SLERP。
5. 比较相机局部坐标系中的相对平移，以及相对旋转误差的测地角；分别除以 1 m，
   平移换算为百分比，旋转换算为 °/m。报告全部重叠片段的 RMSE、P95、最大值和样本数。
6. 不拟合尺度、不删除静止或转弯片段。末尾不足 1 m 的起点不评分，但仍须输出其位姿。
   缺帧、无效位姿、未完成运行均不能通过验收。

本数据有 3638 个图像时刻受参考覆盖，首尾各 22 帧无参考；按上述定义有 3555 个片段，
参考相机累计路程为 `80.5507498398 m`。1 m 是累计路程，因此来回运动可以具有很小净位移。
原生 200 Hz 参考折线与统一图像时刻的折线不同，本轮固定采用后者，不按结果择优更换协议。

参考文件的 `sensor.yaml` 明确说明：它是 Leica 位置和 IMU 的批量融合结果，姿态只由 IMU 观测。
因此旋转指标表示相对这一官方融合参考的误差，不能解释成独立动捕验证的绝对角精度。
参考数据仅由独立评价器读取；原始 IMU 输入来自 `imu0`。

## 已验证的完整结果

| 实验 | 平移 RMSE（%） | 旋转 RMSE（°/m） | ATE（cm） | 有效帧 | 本轮耗时（s） |
|---|---:|---:|---:|---:|---:|
| 原基线，PnP 1.5 px | 1.961688 | 0.178762 | 4.435 | 3682 | 245.22 |
| 锚帧对齐（默认纯双目） | 1.663705 | 0.147587 | 4.663 | 3682 | 402.32 |
| 锚帧对齐 + 重三角化 | 1.673590 | 0.151514 | 7.015 | 3682 | 418.86 |
| 右目光度精化 | 1.866478 | 0.178645 | 3.316 | 3682 | 337.48 |
| 锚帧对齐 + 右目光度精化 | 1.684721 | 0.148607 | 5.638 | 3682 | 445.38 |
| 原基线 + 全帧联合 BA | 1.904592 | 0.174063 | 4.513 | 3682 | 1030.24 |
| 原视觉地图 + 全帧可变偏置 VIO¹ | 1.818853 | 0.157401 | 4.047 | 3682 | 3260.68 |
| 锚帧视觉地图 + 全帧共享偏置 VIO¹ | 1.625117 | 0.138939 | 4.600 | 3682 | 1581.85 |
| 稀疏可变偏置 VIO，软重力¹ | 1.667305 | 0.131897 | 5.045 | 3682 | 37.14 |
| 稀疏可变偏置 VIO，固定重力¹ | 1.668821 | 0.131696 | 4.974 | 3682 | 35.57 |
| 稀疏共享偏置 VIO，视觉 σ=2 px¹ | 2.316622 | 0.112583 | 7.444 | 3682 | 22.72 |
| 稀疏共享偏置 VIO，视觉 σ=5 px¹ | 3.300725 | 0.094037 | 8.366 | 3682 | 28.27 |
| 验收门限 | **<0.5** | **<0.001** | 诊断项 | **3682** | 不设实时要求 |

¹ 从已保存视觉地图重放，本轮耗时不含上游地图生成；不可直接当作完整流水线总耗时比较。
部分实验并发运行，耗时受本机负载影响，仅用于评估计算规模。

默认锚帧方案的 1 m RPE 相比当前原基线改善约 15.2%（平移）和 17.4%（旋转）；
ATE 则由 4.435 cm 变为 4.663 cm，并非所有指标都改善。共享偏置全帧 VIO 的两项 RPE
为 1.625117% / 0.138939°/m，仍分别超过目标约 3.25 倍和 139 倍。

以上均为真实完整运行，使用同一距离评价器，片段数均为 3555。联合 BA 第一轮达到迭代上限，
第二轮报告收敛；降低重投影目标函数并不意味着一定同比例降低轨迹误差。
之前保存的 2 px PnP 版本为 `1.929658% / 0.170722°/m`，与本轮当前源码重跑基线分开记录。

- [当前基线完整报告](../../../results/extras/keyframe_accuracy_1m/baseline_1p5/evaluation_1m.json)
- [联合 BA 完整报告](../../../results/extras/keyframe_accuracy_1m/joint_stereo/evaluation_1m.json)
- [前端组合完整报告](../../../results/extras/keyframe_accuracy_1m/anchor_multiview/evaluation_1m.json)

## 实现机制

### 普通帧联合 BA

新增 `JointStereoOptimizer`，将关键帧和普通帧的双目观测同时约束地图及位姿，固定首帧消除规范自由度。
局部模式保留历史观察帧为固定边界。最终模式使用两轮鲁棒优化，第一轮后剔除重投影异常观测，
再以较紧的鲁棒核精化；帧支持不足时报告失败，不用插值补成有效帧。
本次完整实验第一轮包含 2357246 条观测，第二轮包含 2357139 条。
局部边界回归测试发现固定边界被重新编码，引入微小舍入变化；现已保持固定边界原值。
大问题使用迭代 Schur 与块 Jacobi 预条件，避免显式形成稠密相机 Schur 矩阵。

### 锚帧图像块对齐

为活跃点保留小图像块，以当前位姿和地图深度预测局部平面投影变形。
在当前图像中共同求解块中心平移和仿射亮度参数，减轻逐帧 LK 的累计漂移。
设置位移、亮度增益和残差门限；对齐失败保留原有几何支持。
根据图像梯度及光度残差生成有界信息权重，随后重新进行双目匹配与稳健位姿求解。
锚块定期刷新，只保留活跃点，避免保存全部历史图像。

### 多视角重三角化

利用近期多帧左右观测构建加权重投影线性系统，更新单次视差初始化的深度。
深度进入投影权重；视角不足、条件数不佳或更新过大时不替换原地图点。
新增合成测试验证已知深度、普通帧共同优化及已知亚像素图像平移的恢复。

### 双目惯性批量优化

从 `imu0/data.csv` 读取原始角速度与加速度，读取官方噪声密度及偏置随机游走参数。
图像间隔边界对原始测量插值，执行中点预积分、协方差传播和偏置一阶修正。
状态包含机体姿态、位置、速度和陀螺/加计偏置；共同估计重力，并通过官方相机外参及整流旋转
连接双目重投影残差。相机杠杆臂进入投影和轨迹导出。
初始陀螺偏置由视觉相对旋转与原始角速度估计，重力及速度由视觉轨迹和加速度初始化。
两轮求解之间按新偏置重新预积分。随机游走模型和全程共享偏置模型可分别实验。
`inertial_states.csv` 保存速度、偏置和重力，供评价后的诊断使用。

## 运行与复现

```bash
# 原有纯双目基线
./build/extras/vslam_keyframe_localization \
  --euroc-dir /home/huminghao/data/euroc/MH_01_easy/mav0 \
  --baseline --no-gui --save-map --output results/extras/keyframe_accuracy_1m/repeat_baseline

# 前端组合；各项也可以单独启用
./build/extras/vslam_keyframe_localization \
  --euroc-dir /home/huminghao/data/euroc/MH_01_easy/mav0 \
  --no-gui --anchor-tracking --multiview --save-map \
  --output results/extras/keyframe_accuracy_1m/repeat_frontend

# 对相同视觉输入做惯性精化；缓存必须来自相同数据、标定和帧数
./build/extras/vslam_keyframe_localization \
  --euroc-dir /home/huminghao/data/euroc/MH_01_easy/mav0 \
  --refine-map results/extras/keyframe_accuracy_1m/joint_stereo/online_map.bin \
  --baseline --no-global-ba --imu --gravity-sigma .02 --save-map --no-gui \
  --output results/extras/keyframe_accuracy_1m/repeat_inertial

# 独立验收；不达标返回状态码 1
python3 scripts/evaluate_euroc_distance.py \
  /home/huminghao/data/euroc/MH_01_easy/mav0 \
  results/extras/keyframe_accuracy_1m/repeat_inertial/trajectory.csv \
  --output results/extras/keyframe_accuracy_1m/repeat_inertial/evaluation_1m.json \
  --segments results/extras/keyframe_accuracy_1m/repeat_inertial/segments_1m.csv
```

上述历史实验使用 `--joint-ba` 启用最终全帧联合 BA，该开关已随收尾阶段移除。`--dense-local-ba` 将普通帧纳入局部联合优化，
`--imu-constant-bias` 使用全程共享惯性偏置，`--visual-sigma` 指定惯性批量优化的视觉标准差。
`online_map.bin` 保存序列后优化前的视觉状态，`visual_map.bin` 保存最终视觉精化后、惯性精化前的状态。
缓存不含参考位姿。修改标定或前端算法后，应重新生成缓存。
现有窗口的 1 s 曲线用于原有诊断，本轮 1 m 门限由上述独立评价器验收。


## 右目光度精化与惯性加速模式

左右独立自动曝光会造成亮度差，这是 [EuRoC 官方说明](https://projects.asl.ethz.ch/datasets/euroc-mav/)
列出的已知问题。新增右目图像块精化同时估计亚像素中心、局部平面视差斜率及仿射亮度。
无法收敛、越界、纹理不足或光度误差过大时保留原匹配；通过独立合成图像验证亮度和表面倾斜。
完整实验显示它改善了原基线的平移 RPE 和 ATE，但与锚帧组合未进一步改善两项主要指标，故保留为可选项。

`--imu-stride 10` 在约 2 Hz 状态上联合优化，再用图像之间的原始 200 Hz IMU 传播到所有图像时刻。
位置和速度根据两端已估计状态进行条件化，旋转使用 SO(3) 端点修正；不是用直线补轨迹。
恒加速度测试明确验证普通帧与简单位置插值不同，完整运行仍输出 3682 帧。
`coarse/inertial_states.csv` 保存稀疏状态，顶层同名文件保存全部图像时刻状态。
默认 `--gravity-sigma 0` 固定重力模长为 9.81 m/s²，仅估计方向；`.02` 复现早期软模长先验实验。
现有窗口明确显示“1 s RPE”，其灰色轨迹改称“参考”，避免把融合参考称为独立动捕。

本轮另做了参考模型一致性诊断：仅在独立评价脚本中使用参考偏置，比较原始角速度积分和参考姿态。
该诊断不属于 SLAM 输出或验收结果，参考偏置从未进入 C++ 估计器。
离散中点积分相对该参考的固定 1 s 旋转误差约 0.0364°；锥运动项和三次角速度积分未明显消除差异。
这不是不可突破的精度下界，也不证明门限无法达到。
[原论文](https://www.researchgate.net/profile/Michael_Burri2/publication/291954561_The_EuRoC_micro_aerial_vehicle_datasets/links/56af0c6008ae19a38516937c.pdf)
说明参考由离线最大似然平滑生成，并指出静态随机噪声模型不能覆盖飞行中的所有确定性误差。

## 扩展模块：主动历史点重观测与地图融合

只读诊断中，普通 ORB 历史恢复未接受选定候选；加入估计地图投影引导的跨时段 LK、双向检查、
当前双目验证和 PnP 后，在第 2800、3200、3600 帧得到 48–271 个历史几何内点，
它们均不在当前持续跟踪点集合内。历史地图给出的位姿与当前估计相差约 1–12 cm、0.2–0.5°。
这是跨时段地图不一致的证据和后续闭环候选，尚不代表完整闭环算法已经验证。

- 实施：主动检索历史关键帧，验证重观测，融合重复地图点，随后联合 BA 与惯性精化。
- 原理：让不同时间段的同一物理点共同约束地图，修正当前缺少跨时段关联的问题。
- 模块：新增 `stereo_loop`、`stereo_loop_closure`、`stereo_map_fusion`，接入流水线、CLI、测试和 CMake。
- 规模：本次新增 5 个实现/头文件和 1 个独立测试，修改 6 个现有工程文件；每个 `.cpp` 不超过 500 行。
- 验证：正确闭环、错误闭环拒绝、尺度保持、无参考对照，以及同一完整 1 m 验收协议。

该扩展已实现；前文的完整实验表记录前一阶段，本次扩展的对照单独列在文末。

- [前一阶段完整实验索引](../../../results/extras/keyframe_accuracy_1m/comparison.json)
- [历史重观测只读诊断](../../../results/extras/keyframe_accuracy_1m/guided_reobservation_diagnostic.csv)
- [参考模型一致性诊断](../../../results/extras/keyframe_accuracy_1m/reference_model_consistency.json)


## 前一阶段代码验证

默认参数的最终完整重跑保持 3682 帧有效，1 m RPE 为 **1.663705% / 0.147587°/m**，仍未达标。
与此前单独启用锚帧对齐的结果相比，最大位置差为 `2.59e-11 m`，最大旋转差为 `2.98e-10°`；
时间戳、状态、关键帧和观测数量全部一致，源码哈希与本次运行记录一致。
该次实际耗时为 `362.58 s`；固定 1 s 诊断为 `1.085107 cm / 0.075662°`。

格式化、格式检查、编译和 9 项相关 CTest 通过；关闭 ROS 且 warnings-as-errors 的构建及 5 项相关测试通过。
补充的 120 帧真实数据试跑验证了普通帧局部联合 BA 与最终联合 BA；它是截断诊断，不是完整精度验收。
软重力参数重放也通过一致性核对：最大位置差约 `1.04e-7 m`、最大旋转差约 `3.86e-7°`。
两个无参考对照测试的最大位姿分量差均小于 `4.7e-12`。
18 个新增 C++ 实现/头文件均已纳入构建或格式检查；extras 中最长 `.cpp` 为 409 行。

![完整精度对照](../../../results/extras/keyframe_accuracy_1m/comparison.png)

- [默认参数完整报告](../../../results/extras/keyframe_accuracy_1m/default_verified/evaluation_1m.json)
- [默认参数重跑一致性](../../../results/extras/keyframe_accuracy_1m/default_verified/reproduction_comparison.json)
- [相关测试日志](../../../results/extras/keyframe_accuracy_1m/verification/tests.log)
- [无 ROS / Werror 测试日志](../../../results/extras/keyframe_accuracy_1m/verification/offline_werror_tests.log)
- [源码注册与行数检查](../../../results/extras/keyframe_accuracy_1m/verification/source_checks.json)
- [80 帧交互测试窗口（非完整验收）](../../../results/extras/keyframe_accuracy_1m/verification/runtime_80_frames.png)
- [可导出 PDF 对照图](../../../results/extras/keyframe_accuracy_1m/comparison.pdf)

## ORB-SLAM 方案参考与本轮实现

[ORB-SLAM3 原论文，第 VI 节](https://arxiv.org/pdf/2007.11898)
把跨时段观测复用作为精度来源：候选先做几何验证，再在共视关键帧中验证；双目使用刚体对齐，
融合重复点后通过优化协调回环两侧。文中的 EuRoC 精度表主要是 ATE，不能直接视为本项目的
1 m RPE 达标证据。

[官方 LoopClosing.cc](https://github.com/UZ-SLAMLab/ORB_SLAM3/blob/master/src/LoopClosing.cc)
可核对候选验证、投影匹配、`SearchAndFuse`、地图点替换以及后续优化的调用顺序。
[官方 LocalMapping.cc](https://github.com/UZ-SLAMLab/ORB_SLAM3/blob/master/src/LocalMapping.cc)
在共视邻居间主动寻找关联、融合重复点，并进行局部 BA。本轮借鉴这些机制，使用现有 LK 与 Ceres
自行实现，未引入 ORB-SLAM 的词袋、Atlas、g2o 或其源代码。

当前新增 `--loop-closure` 为可选模式：

- 在正常关键帧处理时按估计位置和朝向检索至少相隔 10 s 的历史关键帧，最多尝试六个分散候选。
- 以地图投影引导双向 LK，检查平面形变后的零均值图像块相关性、双目深度、PnP 内点及图像覆盖。
- 要求两个历史视角分别通过验证，估计位姿一致且共享至少 15 个几何内点；这与原论文的三个活跃
  共视关键帧验证并不相同，属于适配当前框架的实现。
- 重观测连接到历史点；近邻重复点合并到统一 ID，并重写所有帧的观测。同一幅图中分别出现过的
  两个点拒绝合并，避免错误关联沿地图传播。
- 保持原世界坐标和双目基线，不拟合尺度，不把验证所得位姿直接覆盖到轨迹；局部 BA 和最终
  普通帧联合 BA 协调新旧观测，再按需进行现有惯性精化。

候选搜索依赖当前估计的历史位置与朝向，较大漂移或视角变化可能超出其搜索范围；
本轮没有实现 ORB-SLAM 的全局词袋检索、Atlas 或完整位姿图优化。

缓存重放时也可搜索历史关联。`loop_closures.csv` 记录历史帧、独立确认帧、内点、合并数量及
验证位姿差；`run.json` 记录总查询、候选、关联和融合数量。轨迹覆盖与验收门限保持不变。

### 地图融合的完整缓存核对

完整视觉缓存得到 190 次通过双历史视角验证的关联，其中 187 帧产生新约束，合并 2522 个重复点，
增加 18944 条观测。规范点数量从 92966 变为 90444；原始数组保留退役索引，以兼容前端缓存，
因此 `run.json` 的 `landmarks` 表示原始索引数量，不是去重后的点数。
累计观测从 2324428 条变为 2343372 条，每帧仍无重复点 ID。跨越 10 s 的点从 1423 个增至 5745 个，
最长观测跨度从 46.0 s 增至 183.3 s。

对同一完整缓存分别使用含参考目录的原始数据路径，以及仅包含 `cam0`、`cam1`、`imu0`
的隔离路径执行历史关联；`online_map.bin`、`visual_map.bin`、`trajectory.csv`、`loop_closures.csv`
四个文件逐字节一致。参考只由独立评价器在估计完成后读取。

- [地图点与观测守恒核对](../../../results/extras/keyframe_accuracy_1m/loop_verification/map_conservation.json)
- [完整历史关联的无参考对照](../../../results/extras/keyframe_accuracy_1m/loop_verification/reference_isolation.json)
- [新增模块与相关测试日志](../../../results/extras/keyframe_accuracy_1m/loop_verification/tests.log)
- [无 ROS / Werror 构建测试](../../../results/extras/keyframe_accuracy_1m/loop_verification/offline_werror_tests.log)

### 运行方式

```bash
# 完整在线跟踪：正常跟踪期间主动历史关联，最终进行联合 BA
./build/extras/vslam_keyframe_localization \
  --euroc-dir /home/huminghao/data/euroc/MH_01_easy/mav0 \
  --loop-closure --save-map --no-gui \
  --output results/extras/keyframe_accuracy_1m/repeat_loop_online

# 显示运行窗口时把 --no-gui 换成 --gui；精度仍由独立评价器验收
python3 scripts/evaluate_euroc_distance.py \
  /home/huminghao/data/euroc/MH_01_easy/mav0 \
  results/extras/keyframe_accuracy_1m/repeat_loop_online/trajectory.csv \
  --output results/extras/keyframe_accuracy_1m/repeat_loop_online/evaluation_1m.json
```

`--loop-closure` 保持为可选功能；`--baseline` 会关闭该选项及此前增强功能。
`--no-ba --loop-closure --save-map --refine-map FILE` 仅生成融合缓存，用于公平对照，不能视为已优化结果。
缓存地图必须来自相同的图像时间戳、相机标定和数据序列。原来的 1 s 窗口曲线不代替 1 m 验收。

## 历史关联扩展的完整对照

以下每项都保留 3682 个有效图像位姿，使用相同的 3555 个完整 1 m 片段；**当前仍未达到新门限**。

| 方案 | 平移 RMSE（%） | 旋转 RMSE（°/m） | ATE（cm） | 本次耗时（s） |
|---|---:|---:|---:|---:|
| 此前锚帧双目 | 1.663705 | 0.147587 | 4.663 | 402.32 |
| 原地图重复一次 BA¹ | 1.663483 | 0.147524 | 4.662 | 15.13 |
| 历史融合 + 关键帧 BA¹ | 1.593913 | 0.148741 | 1.480 | 49.53 |
| 历史融合 + 全帧视觉 BA¹ | 1.586031 | 0.148599 | 1.457 | 521.95 |
| 完整在线历史融合 + 全帧 BA | 1.564593 | 0.146943 | 1.745 | 1042.01 |
| 融合地图 + 稀疏可变偏置 VIO，σ=0.5 px¹ | 1.577271 | 0.132106 | 1.523 | 59.00 |
| 融合地图 + 稀疏可变偏置 VIO，σ=2 px¹ | 1.866600 | 0.116280 | 2.044 | 62.53 |
| 融合地图 + 全帧共享偏置 VIO，10 次迭代¹ | 1.546874 | 0.141317 | 1.420 | 703.92 |
| 验收门限 | **<0.5** | **<0.001** | 诊断项 | 不设实时要求 |

¹ 缓存重放耗时不含上游地图生成。融合缓存单独花费 229.69 s；不同试验有并发负载，
这些时间不是受控性能基准。稀疏 VIO 使用关键帧 BA 后的融合地图，状态间隔 10 帧，重力模长固定为 9.81。
全帧视觉 BA 两轮分别在 14、13 次迭代时报告收敛；在线全帧 BA 两轮分别在 10、9 次时报告收敛。
全帧共享偏置 VIO 以全帧视觉 BA 后的融合地图为输入，逐图像优化全部状态，使用固定重力模长。
两轮各设置最多 10 次迭代，均报告 `NO_CONVERGENCE`；解可用且输出完整，但不能称为已收敛。

原地图重复 BA 的 RPE 几乎不变。融合后的全帧视觉 BA 将 ATE 从 4.663 cm 降至 1.457 cm，
但 1 m RPE 只有小幅改善，旋转相对原默认略有变差。在线方案的平移、旋转 RPE 分别改善约
6.0%、0.44%，ATE 为 1.745 cm。不能把全局 ATE 改善当成短距离 RPE 达标。
提高惯性权重的稀疏试验降低了旋转误差，但平移变差；因此不将不同配置的最佳数字拼成一个结果。
全帧共享偏置 VIO 的平移 RPE 为 1.546874%，ATE 为 1.420 cm，旋转为 0.141317°/m，
仍分别超过两项门限约 3.09 倍、141 倍。其固定 1 s 诊断为 0.992454 cm / 0.065987°，
该旧诊断通过仍不代表新的 1 m 门限通过。

本轮新增模块、CLI 和流水线均通过格式化与格式检查、编译和 10 项相关 CTest；
关闭 ROS 且 warnings-as-errors 的构建及 6 项测试通过。

- [在线完整验收报告](../../../results/extras/keyframe_accuracy_1m/loop_online/evaluation_1m.json)
- [缓存全帧 BA 报告](../../../results/extras/keyframe_accuracy_1m/loop_cached_joint/evaluation_1m.json)
- [稀疏惯性精化报告](../../../results/extras/keyframe_accuracy_1m/loop_cached_imu_coarse/evaluation_1m.json)
- [全帧惯性精化报告](../../../results/extras/keyframe_accuracy_1m/loop_cached_imu_full_10/evaluation_1m.json)
- [各完整运行的源码与观测支持核对](../../../results/extras/keyframe_accuracy_1m/loop_verification/complete_runs.json)
- [本轮完整结果 JSON](../../../results/extras/keyframe_accuracy_1m/loop_comparison.json)
- [本轮完整结果 CSV](../../../results/extras/keyframe_accuracy_1m/loop_comparison.csv)
- [可导出 PDF 对照图](../../../results/extras/keyframe_accuracy_1m/loop_comparison.pdf)

![历史重观测与融合完整对照](../../../results/extras/keyframe_accuracy_1m/loop_comparison.png)

复现已验证的全帧惯性精化配置（使用本地已生成的相同融合缓存）：

```bash
./build/extras/vslam_keyframe_localization \
  --euroc-dir /home/huminghao/data/euroc/MH_01_easy/mav0 \
  --refine-map results/extras/keyframe_accuracy_1m/loop_cached_joint/visual_map.bin \
  --no-ba --imu-constant-bias --global-iterations 10 --no-gui \
  --output results/extras/keyframe_accuracy_1m/repeat_fused_inertial
```

各目录的 `command.json` 或 `input_provenance.json` 记录输入与参数，`source_manifest.json`
记录本次源码哈希。缓存试验的 `run.json` 中 `loop_closure` 可为 false，因为历史关联已经保存在
输入缓存中；本轮对照 JSON 另以 `uses_fused_input_map` 明确标识。所有本轮完整 1 m 验收报告的 `passed` 均为 false。

## 2026-10-20 SOFT 四图检查：后续双数据集批次

后续用户已将旋转作为诊断项；验收目标为MH01与KITTI00完整固定1m平移RMSE均<0.5%，无耗时限制。本文上方早期实验保持原记录。新基线为b47e88d，不与早期PnP基线混作同次实验。

SOFT迁移采用独立右图时间跟踪：前帧右图的真实匹配点，通过正反向LK跟踪到当前右图，与当前双目匹配比较；正反向误差须<0.6px，两条路径分歧须<0.5px。只对可评估旧双目点进行整条观测拒绝，未知/新点保留原路径；正常、锚帧回退和恢复三入口一致。默认关闭，CLI为`--stereo-cycle`。它不等于完整SOFT复现，也未改变标定或评价。

| 完整1m平移RMSE | 新基线b47 | R8同binary OFF | R8 ON最终 | ON全局精化前 |
|---|---:|---:|---:|---:|
| MH01（3682帧/3555段） | 1.635791% | 1.573891% | 1.541257% | 1.615280% |
| KITTI00（4541帧/4540段） | 4.186618% | 4.110502% | 4.099215% | 4.237991% |

R8两集最终均提升而保留，但MH在线误差相较OFF的1.608118%略退化，不宣称各阶段均改善。最终流程包含关键帧全局BA、普通帧精化和全帧Joint；两阶段差值不归因单个求解。ON旋转为MH0.147313°/m、KITTI0.180201°/m。两集均未达0.5%。

模型：规划/实施/关键审核GPT-6.1 Sol（用户批准替代配额受限Luna），另由fresh Sol独立复审。隔离源码8027ebc的全部112项测试通过、4次实际完整native0、全部输入和端点审计通过；ROOT9文件安全同步、254源码/配置一致并重新编译，ROOT新112回归已通过（664.60秒），本地完整双集复验已完成；独立V101验证失败。第9轮仅local8→16，两集完整退化到MH1.574631%、KITTI4.099933%，正式拒绝并恢复8；第10轮仅现有dense-local-ba路径，完整final为MH1.563773%、KITTI4.104732%，两集退化正式拒绝；10因素搜索结束。最终保留R8，本地新binary完整结果为MH1.541257193%、KI4.099168006%；两集轨迹完整但未达0.5%。独立V101原seed与best各一次都在零基frame1763失跟，仅有1763帧progress，无完整RPE，不能声称独立验证通过；未重试或按前缀择优。

[SOFT迁移研究](soft_slam_transfer_research.md)；[R8完整审计](../../../autoresearch/loop-261019-0834-orb2-near/round-08-soft-cycle/parent_audit.json)；[当前状态](../../../autoresearch/loop-261019-0834-orb2-near/state.json)。

最终完整证据与全部失败实验：[十因素收尾报告](../../../autoresearch/loop-261019-0834-orb2-near/results.md)、[最终审计](../../../autoresearch/loop-261019-0834-orb2-near/final-verification/parent_audit.json)。
