# 精度继续优化：调研与实验记录

2026-10-18。**尚未达到 0.5% / 0.001°/m。**

## 验收保持不变

MH_01_easy 的 3682 张双目图像必须全部输出有效位姿。评价保持原始标定、物理 cam0
坐标和尺度，不改变真值、不拟合尺度、不删除慢速或转弯片段。在真值覆盖的 3638
个图像时刻上，使用全部 3555 个精确 1 m 重叠片段。真值只由独立评价程序读取；
本框架估计与标定试验的输入目录没有真值目录。

## 方法与接入

| 方法 | 依据 | 本地接入 |
|---|---|---|
| ORB-SLAM3 独立对照 | 比较成熟双目/惯性系统；论文 ATE 不等于本项目 RPE 门限 | `experiments/orb_baseline`，独立进程避免 OpenCV 3.4/4.2 ABI 混用 |
| 近期共视地图补观测 | 找回相邻帧跟踪丢失的已有地图点，延长观测寿命 | `stereo_local_map.*`，`--local-map` |
| 静止约束 | 图像小位移和低 IMU 方差共同检测；body 零速度、零角位移软约束 | `imu_stationary.*`，`--imu-stationary` |
| 分阶段惯性初始化 | 固定视觉位姿，先解速度、重力和加计偏置，再联合优化 | `inertial_initializer.cpp`，`--imu-init` |
| 数值与收敛诊断 | 非共轴多步数值导数检查，记录梯度、信赖域、线性迭代和完整 Summary | 修正中点扰动运输及 SO(3) 右雅可比；`--imu-rounds`、`--imu-solver` |
| 带先验的自标定 | 冻结图像估计旋转，估计 gyro 偏置、对称尺度/非正交、外参旋转和时延 | `scripts/calibrate_euroc_gyro.py`，分阶段试验，非完整联合自标定 |
| 多视图光度 BA | 联合关键帧位姿、host 逆深度和逐帧仿射亮度；双目几何固定尺度 | `stereo_direct.*`，`--photometric-ba`，实验开关 |
| Basalt 对照 | 比较另一种跟踪、惯性优化与标定模型 | 本地隔离构建，结果另行记录 |
| 独立 AprilGrid 相机标定 | 使用作者公布的 EuRoC 标定序列结果，比较系统性投影/双目外参误差 | `euroc_reader.cpp` 支持 `equidistant`，原始图像重新跟踪 |

一次来源：

- [ORB-SLAM3 官方代码](https://github.com/UZ-SLAMLab/ORB_SLAM3)，
  [LocalMapping](https://github.com/UZ-SLAMLab/ORB_SLAM3/blob/master/src/LocalMapping.cc)。
  本项目借鉴共视地图搜索思路，不是完整 BoW/Atlas 实现。
- [OpenVINS 静止更新](https://docs.openvins.com/update-zerovelocity.html)。
  恒速旋转也可能具有低 IMU 方差，必须结合视觉证据。
- [Ceres 求解文档](https://ceres-solver.readthedocs.io/latest/nnls_solving.html)。本机实际链接
  Ceres 1.14，选项以本机接口为准。
- [Full Self-Calibration for Visual-Inertial Navigation Systems](https://arxiv.org/abs/2201.09170)。
  激励与可观测性决定可以开放哪些标定参数。
- [Kalibr 相机 IMU 标定](https://github.com/ethz-asl/kalibr/wiki/Camera-IMU-calibration)，
  [IMU 内参标定](https://github.com/ethz-asl/kalibr/wiki/Multi-IMU-and-IMU-intrinsic-calibration)。
  常规标定需要对应采集，不能把 MH01 普通场景当 AprilGrid 数据。
- [Photometric Bundle Adjustment](https://arxiv.org/abs/1608.02026)、
  [Stereo DSO](https://arxiv.org/abs/1708.07878)。本地实现采用联合优化思路，
  不是完整复现，没有相机响应曲线与完整辐射标定。
- [Pixel-Perfect SfM](https://arxiv.org/abs/2108.08291)：可继续比较特征度量调整；
  接入时必须保留双目尺度与惯性约束。
- [Basalt 官方镜像](https://github.com/VladyslavUsenko/basalt)。
- [Double Sphere 作者公开标定与复现命令](https://cvg.cit.tum.de/research/vslam/double-sphere)。
  页面 EuRoC Kalibr 示例使用官方 `cam_april.bag` 的 20–40 s 标定双目，
  `imu_april.bag` 标定相机/IMU；与页面另一个单相机 `EUROC.bag` 实验区分。

## 独立相机标定对照

本地 Kalibr 可用，但未找到本传感器的原始 AprilGrid 包。原 ETH 下载入口不可用，
新归档入口返回限制响应。本次使用上面作者公开的
[EuRoC 标定结果包](https://cvg.cit.tum.de/_media/research/vslam/double-sphere/euroc.zip)，
不是自行重标定，也未完成独立靶标留出验证。ZIP 完整性检查通过，SHA256 为
`3f0372abd1b04f26be12d7a2d6da825845583edb317cfb3364886b533f2a6a6e`。

选择 `pinhole-equi/camchain-..cam_april.yaml` 中的相机内参、等距畸变和双目外参。
相机标定报告的双目基线约 0.110094 m，像素重投影标准差约 0.105–0.112 px；
这是靶标拟合结果，不是 MH01 轨迹精度。

`scripts/prepare_euroc_camera_calibration.py` 生成新的无真值输入目录：原始图像、
图像时间戳和 IMU 仅链接，原始数据不修改。左相机 body 外参保持原始值；右相机
外参由 `T_B_C1 = T_B_C0_original * inverse(T_C1_C0_published)` 构造。
因此当前纯视觉对照保持原来的物理 cam0 定义，不引入作者重新拟合的相机/IMU外参。
评价仍读取原始数据集和固定原始 cam0 外参，禁止通过更换评价坐标获得收益。

读取器按畸变模型选择 OpenCV 的常规或 fisheye 整流，拒绝左右混合模型。
新测试覆盖两种模型的像素反投影、双目极线对齐、视差符号及米制深度恢复。
旧整流地图不可复用；100 帧原始双目试跑完成后，从头运行完整 3682 帧。

```bash
python3 scripts/prepare_euroc_camera_calibration.py \
  /home/huminghao/data/euroc/MH_01_easy/mav0 \
  /tmp/vslam_euroc_published_calibration.zip /tmp/euroc_equi_repeat/mav0
./build/extras/vslam_keyframe_localization \
  --euroc-dir /tmp/euroc_equi_repeat/mav0 --no-gui --save-map \
  --output /tmp/euroc_equi_repeat_result
python3 scripts/evaluate_euroc_distance.py \
  /home/huminghao/data/euroc/MH_01_easy/mav0 \
  /tmp/euroc_equi_repeat_result/trajectory.csv \
  --output /tmp/euroc_equi_repeat_result/evaluation_1m.json
```

惯性对照在新生成的 `visual_map.bin` 上运行 `--no-ba --imu-init --imu-stationary
--imu-stride 10 --imu-rounds 4 --global-iterations 60`，输出所有图像位姿。
进一步的独立相机/IMU 外参对照通过转换脚本的 `--published-imu-extrinsic` 开关生成
另一目录，使用同包 `camchain-imucam-..imu_april.yaml` 的 `inverse(T_cam0_imu)`。
该开关仅改变估计器的 IMU 外参；输出仍为物理 cam0，评价仍用原始固定外参。
已核对两目录的相机间相对变换一致到 1e-12，内参与图像相同，所以可以复用本次新标定
生成的视觉地图，不可使用先前原始标定生成的地图。

## 完整序列结果

| 试验 | 有效帧 | 平移 RMSE % | 旋转 RMSE °/m | 达标 |
|---|---:|---:|---:|---|
| 共享偏置追加对照，旧求解路径 | 3682 | 1.621743 | 0.131011 | 否 |
| 新初始化 + 静止 + stride 10 + 四轮重积分 | 3682 | 1.577273 | 0.132105 | 否 |
| 全帧惯性 + 初始化/静止 + cluster，三轮收敛 | 3682 | 1.542842 | 0.141249 | 否 |
| 自标定 + 新初始化 + 静止 + stride 10 | 3682 | 1.576695 | 0.135817 | 否 |
| 近期地图补观测，逐帧重估 | 3682 | 1.589314 | 0.149068 | 否 |
| 补观测 + 全帧联合 BA | 3682 | 1.590083 | 0.149433 | 否 |
| 多视图光度 BA + 普通帧重估 | 3682 | 1.608150 | 0.154160 | 否 |
| Basalt，提供的 EUCM 标定/默认窗口 | 3682 | 1.974978 | 0.212443 | 否 |
| Basalt，25 关键帧窗口/15 次优化/传感器噪声参数 | 3682 | 2.153777 | 0.331757 | 否 |
| 独立 AprilGrid pinhole-equi 标定，原始图像重跑 | 3682 | 1.637760 | 0.145174 | 否 |
| 同一相机标定 + 分阶段初始化/静止/stride 10 惯性 | 3682 | 1.683040 | 0.131426 | 否 |
| 同一相机标定 + 作者公开的相机/IMU 外参 + 同上惯性 | 3682 | 1.682616 | 0.139377 | 否 |

上述惯性求解均已收敛；新初始化一组的后续重积分几乎不再改变目标。
不能将这个配置的剩余误差继续解释为迭代次数不足。自标定旋转 RPE 增加，
所以候选标定不采用为默认值。

近期地图试验增加 291917 条观测。全帧 BA 两轮分别在 10/9 次迭代收敛，
但收益没有超过此前配置。光度 BA 联合 23348 个逆深度和 157920 个 patch，
25 次迭代收敛；目标下降不代表参考 RPE 改善，最终结果略差，因此均保留为实验开关。

完整汇总及可导出图片由 `scripts/summarize_keyframe_accuracy.py` 生成，位于
新试验目录的 `comparison.json/.csv/.png/.pdf`。

[实验汇总 JSON](../../../results/extras/keyframe_accuracy_1m/research_20261018/comparison.json) ·
[可导出 PDF](../../../results/extras/keyframe_accuracy_1m/research_20261018/comparison.pdf)

新试验目录：`results/extras/keyframe_accuracy_1m/research_20261018/`。
完整试验保留 `command.json`、`run.json`、`run.log`、`evaluation_1m.json`、
`segments_1m.csv`，以及惯性求解的逐轮报告、迭代 CSV。

`initialized_stationary_full_sparse` 在设置的 5 GiB 进程地址空间限制下遇到
`std::bad_alloc`。没有完整轨迹，不报告精度，也不能据此断言算法无法收敛。
该限制用于避免挤占桌面进程内存。

全帧 cluster 预条件惯性求解三轮均收敛（21/1/1 次迭代），耗时约 1212 s。
其平移仅比之前受迭代上限限制的全帧结果小幅下降，不能解释约 140 倍旋转门限差距。
目录保存本次准确二进制及 SHA256，避免后续重新编译后混淆试验来源。

公开相机标定的纯视觉对照耗时 403.47 s，3682 帧全部有效，仍评价全部 3555 个
1 m 片段。相比默认视觉配置的 1.663705% / 0.147587°/m 只有小幅改善，
没有达到任一门限。新标定、来源记录及转换脚本快照保存在
`published_equidistant_calibration`，完整重跑在 `published_equidistant_visual`。
同一新地图加入分阶段惯性初始化、静止约束与 stride 10 求解，耗时 54.32 s；
四轮重积分均收敛，但平移增加、旋转下降，仍不达标。
继续采用同包独立 `imu_april` 相机/IMU 外参的对照耗时 52.49 s，四轮同样收敛，
旋转误差反而增加。上述三组均输出全部 3682 个有效位姿、评价全部 3555 个相同片段，
未删帧或更换参考。独立标定候选没有替换默认配置。

## 外部对照的完整性

| 对照 | 最终帧数 | 正式验收 | 同样 3555 段的诊断 RPE（% / °/m） |
|---|---:|---|---|
| ORB-SLAM3 双目 | 3665/3682 | 不通过，末尾缺 17 帧 | 1.767191 / 0.174847 |
| ORB-SLAM3 双目惯性，修正整流外参 | 3678/3682 | 不通过，开头缺 4 帧 | 1.895797 / 0.137804 |

缺帧恰好在真值覆盖区间之外，所以可以对同样全部片段计算诊断值，没有筛选片段。
但正式验收仍因轨迹不完整而失败，不插值补帧。原版外部库 `Shutdown()` 不保证
最终 GBA 完全结束，报告明确记录该语义，不声称最终全局优化已经收敛。

Basalt 使用已有官方源码构建，`scripts/run_basalt_baseline.py` 保存配置、校准、
二进制哈希与原始 body 轨迹。其原版示例会在估计线程结束后计算 ATE，因此这两组输入
保留原始真值目录；已核对 `vio.cpp`：初始化使用零偏置，估计队列不使用真值，
参考只用于结束后的评价。最终 1 m 验收仍使用本项目独立评价器，未采用内部 ATE 替代。

构建与运行：

```bash
cmake -S experiments/orb_baseline -B /tmp/vslam_orb_baseline_build \
  -DORB_SLAM3_ROOT=/home/huminghao/vslam/ORB_SLAM3 \
  -DOpenCV_DIR=/home/huminghao/lib/opencv_3.4.2_install/share/OpenCV \
  -DPangolin_DIR=/home/huminghao/lib/pangolin_0.5_orb_install/lib/cmake/Pangolin
cmake --build /tmp/vslam_orb_baseline_build -j2
python3 scripts/run_orb_baseline.py /tmp/vslam_orb_baseline_build/orb_baseline \
  /home/huminghao/vslam/ORB_SLAM3 /tmp/keyframe_loop_no_reference \
  /tmp/orb_inertial_repeat --inertial
```

惯性设置使用 `T_B_Crect = T_B_Cphysical * diag(R_left.transpose(),1)`。
最终 body 输出通过原始固定 `T_B_Cphysical` 转成评价 cam0，纯双目整流相机旋转
转换回物理 cam0。只在 2 µs 容差内唯一恢复输入整数时间的浮点表示，不恢复缺失位姿。

## 自标定限制

标定使用 367 个互不重叠的约 0.5 s 旋转片段，按十秒时间块划分训练/留出集，
分别为 247/120 段。只读图像估计旋转与 IMU，不读真值。这是同一视觉轨迹上的
传感器一致性检查，不等同于独立数据集验证。

留出旋转残差 RMSE 从 0.047909° 降至 0.044963°。模型包含三维 bias、六维对称
gyro 校正、三维外参旋转和一维时延；对称模型避免 gyro 坐标旋转与外参重复自由度。
只有求解成功、留出改善超过 2%、数据雅可比在先验尺度上有足够奇异值、参数不贴边时
才导出候选标定。

本次时延约 -78.1 µs。派生 IMU 在起点显式线性外推 78103 ns，记录于
`boundary_sensor_linear_extrapolation_ns`；这是有界传感器边界模型，不是轨迹或真值
外推。原始数据集不修改，派生目录没有真值。gyro 校正后暂用最大奇异值放大标量噪声，
无法表示完整交叉协方差，因此属于受限模型试验。合成测试覆盖参数恢复和退化拒绝。

## 参考与图像一致性诊断

`scripts/diagnose_euroc_reference_geometry.py` 仅用于评价。对同一批匹配，
每十帧取一个起点，检查 10/20/40 帧跨度、至少 30 个共享点、参考平移至少 5 cm 的图像对。
这些筛选仅用于诊断，不改变 1 m 验收片段。

| 图像跨度 | 当前估计极线误差中位数 px | 参考极线误差中位数 px |
|---|---:|---:|
| 0.5 s | 0.0814 | 0.2035 |
| 1 s | 0.1064 | 0.3127 |
| 2 s | 0.1369 | 0.5119 |

匹配由估计器筛选过，偏差也可能来自跟踪、标定或时序，不能据此证明参考错误或建立
精度下限。另对四个不使用真值检测出的 2 s 近静止窗口，参考旋转变化为
0.031–0.054°，当前估计为 0.002–0.011°；仅作一致性诊断，不反向生成任何姿态修正。

原始 `state_groundtruth_estimate0/sensor.yaml` 明确说明参考为 Leica 位置与 IMU 的
批量融合，姿态只由 IMU 观测。它不是独立光学动捕角度；这会影响极小旋转门限的解释，
但本轮仍保持已确认的固定验收，不更换参考。

## 工程验证

格式化和格式检查通过，工程与独立 ORB 对照构建成功。19 项相关 CTest 全部通过，
包括多轴预积分/协方差数值验证、静止检测拒绝运动/间断、光度联合尺度恢复、
gyro 自标定恢复与退化拒绝、完整序列、惯性真值隔离和 Qt 界面。
完整序列 CTest 的旧 1 s 验收通过不代表本轮 1 m 验收通过。

等距模型扩展后再次完成全工程编译，18 项选定 CTest 全部通过（包括一个自动依赖的
仿真夹具，排除耗时的旧完整序列/旧验收）。新相机模型测试及三种惯性真值隔离、
Qt 控制与评价均通过。转换脚本的输出与本轮全序列实际使用的相机 YAML、原始输入链接
逐项一致，派生目录没有参考数据；100 帧试跑正常。

## 判断标准

没有用论文结果保证该数据集一定达标。继续按完整序列的两个固定门限判断收益，
不把 ATE、传感器残差或旧 1 s RPE 替代当前验收。未通过的候选保留为实验开关，
默认配置不自动切换。
