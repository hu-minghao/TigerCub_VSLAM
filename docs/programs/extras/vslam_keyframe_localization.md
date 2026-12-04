# 扩展 · 关键帧定位

观察普通帧定位、关键帧选择、地图扩充和局部 BA。

## 双目建图启动方式

构建前安装 FBoW 0.0.1，使 CMake 能找到它的包配置。下例同时设置了可选的数据集测试路径和测试词典。

```bash
cmake -S . -B build -DVSLAM_BUILD_EXTRAS=ON \
  -DVSLAM_EUROC_MAV0_DIR=/home/huminghao/data/euroc/MH_01_easy/mav0 \
  -DVSLAM_LOOP_TEST_VOCABULARY=/home/huminghao/vslam/catkin_monovo_ws/src/vo/vocab/orb_vocab.fbow
cmake --build build -j
```

无窗口运行 MH_01。

```bash
./build/extras/vslam_keyframe_localization \
  --euroc-dir /home/huminghao/data/euroc/MH_01_easy/mav0 \
  --output results/extras/keyframe_mh01_latest \
  --no-gui \
  --loop-vocabulary /home/huminghao/vslam/catkin_monovo_ws/src/vo/vocab/orb_vocab.fbow \
  --stereo-cycle \
  --profile-frontend
```

桌面运行把 `--no-gui` 换成 `--gui`；程序默认暂停，点击底部“运行”开始。

GUI 与无窗口模式都在回环和局部 BA 排空后自动完成，随后可以保存最终轨迹和地图。

以下参数控制线程、检测工作量和地图导出。

| 参数 | 含义 | 默认 |
|---|---|---|
| `--frontend-threads N` | 前端 stereo/anchor 特征级并行线程数，1 = 旧串行 | 4 |
| `--backend-threads N` | 后台回环几何/查询并行线程数 | 2 |
| `--loop-features N` | 回环 ORB 特征预算 | 2000 |
| `--async-correction-fast-path` / `--no-...` | 修正快速路径开关 | 开 |
| `--async-correction-targeted-observers` / `--no-...` | 只为本轮相关点建观测表 | 开 |
| `--map-vocabulary FILE` | 保存描述子地图时使用的 FBoW 词典 | 见下 |

- 常规双目建图一定启动异步回环。程序启动前检查 FBoW 0.0.1 和有效词典。词典按
  `--loop-vocabulary FILE`、`VSLAM_LOOP_VOCABULARY`、本机默认路径的顺序选择。
- `--baseline` 重置前端优先级和部分运行选项，异步回环仍会启动。归档回放和已有长期地图定位分别使用各自的入口。
- `--backend-threads 2` 明显降低回环反馈延迟和 EOF 排空时间，但会与前端争用 CPU；若只关心前端
  延迟，可改成 `--backend-threads 1`。
- 异步回环的前后轨迹证据（`loops/<current>/before_graph.*`、`after_graph.*`）在排空后统一写出，
  不占用前端修正窗口。
- 固定 1 m 评价：

```bash
python3 scripts/evaluate_euroc_distance.py \
  /home/huminghao/data/euroc/MH_01_easy/mav0 \
  results/extras/keyframe_mh01_latest/trajectory.csv \
  --output results/extras/keyframe_mh01_latest/evaluation_1m.json
```

评价器在 0.5% 目标未达到时会返回非零；这属于目标未达，不是运行失败。

启用 `--joint-ba` 时的历史实测（MH_01 完整 3682 帧）：前端 mean 100.77 ms、
p95 224.04 ms；最终 1 m 平移/旋转 RPE 1.605240% / 0.146414°/m；progress
1.594552% / 0.161968°/m；8 条回环。该结果尚未达到 0.5% / 0.001°/m 目标，不能标为达标。
这些数据来自旧版收尾流程，适用于对应的历史配置。当前版本在排空异步回环和局部 BA 后导出轨迹。

### 保存地图（GUI）

完整运行结束后，底部保存按钮启用；第一次点击会选择一个保存目录，两个按钮共用该目录：

- `保存位姿/点云`：写 `poses.tum`（全部帧 TUM）和 `points.pcd`（二进制 XYZ 点云）。
- `保存描述子地图`：写 `poses.tum`、`points.pcd`、`keyframes.bin`（每关键帧 ORB 描述子、
  point ID、位姿）、`bow.bin`（每关键帧 BoW）和 `meta.json`，该目录可单独作为地图包使用。
- 保存按钮在**暂停于帧边界**或完整结束后均可用；数据跑到一半暂停时保存的是
  当前已处理地图（不完整，不能作为完整序列结果）。第一次保存时选择一个目录，两个按钮共用。
- 目标目录已有同名文件时会先询问是否覆盖。
- 保存描述子地图默认使用
  `/home/huminghao/vslam/catkin_monovo_ws/src/vo/vocab/orb_vocab.fbow`；可用
  `--map-vocabulary FILE` 或 `--loop-vocabulary FILE` 覆盖。词典缺失时保存按钮报错。
- 当前阶段只实现保存；加载地图并重定位在下一阶段实现。


## EuRoC 双目离线运行与验收

桌面实时调试使用 `--gui`，布局、特征时长色阶、运行控制和指标定义见
[运行时可视化说明](keyframe_runtime_visualization.md)。

本机完整验收数据与改动记录见 [MH_01_easy 验证报告](keyframe_mh01_validation.md)。
新的固定 1 m 目标、算法改进和完整对照见 [1 m 精度实验](keyframe_accuracy_1m.md)。
当前已验证方案尚未达到 `0.5% / 0.001°/m`，原有 1 s 指标通过不代表新目标通过。

真实数据的米制定位使用 `--euroc-dir`，传入 MH_01_easy 的 `mav0` 目录。
该入口按原始纳秒时间戳读取全部左右图像，不经过 ROS 回放队列，也不跳帧。
默认读取 cam0/cam1 图像及其标定，启用锚帧图像块对齐；`--imu` 另读取 imu0 原始测量。
定位算法不读取真值；`--gui` 的独立评价模块读取参考用于显示。

```bash
cmake -S . -B build -DVSLAM_BUILD_EXTRAS=ON
cmake --build build --target format
cmake --build build --target format-check
cmake --build build -j3

./build/extras/vslam_keyframe_localization \
  --euroc-dir /home/huminghao/data/euroc/MH_01_easy/mav0 \
  --output results/extras/keyframe_mh01

python3 scripts/evaluate_euroc_distance.py \
  /home/huminghao/data/euroc/MH_01_easy/mav0 \
  results/extras/keyframe_mh01/trajectory.csv \
  --output results/extras/keyframe_mh01/evaluation_1m.json \
  --segments results/extras/keyframe_mh01/segments_1m.csv
```

评估依赖 NumPy、SciPy；绘图额外需要 Matplotlib。
未安装完整 ROS1 依赖时仍可构建双目离线入口；需要 ROS 时应先加载对应 ROS 环境。

矫正针孔模式使用完整双目标定校正图像，原始鱼眼模式使用 `--image-mode raw` 直接读取原图。两者
都依据相机标定初始化米制地图，通过亚像素 LK 连续跟踪、双目一致性检查和位姿精化估计相机运动。
关键帧局部 BA 同时优化位姿与三维点，并将窗口外已有观测作为固定边界约束。
失跟时检索历史关键帧描述子，通过几何验证恢复原地图中的位姿；恢复失败会报错退出。
序列结束后等待回环和局部 BA 排空，再输出最终地图和轨迹。
双目提供米制尺度。默认纯视觉路径使用锚帧 patch 重对齐和有界信息权重。`--imu` 开启惯性批量优化。
异步后端检索历史关键帧，独立验证双目回环约束，提交位姿图修正并尝试融合重复地图点。
详见 [异步双目回环](async_stereo_loop.md)。
所有路径均不使用真值做初始化、偏置估计、尺度拟合或补轨迹。

前端优先模式默认使用 250 个针孔目标特征或 160 个鱼眼目标特征。默认局部 BA 窗口为 10 个关键帧，局部 BA 迭代预算为 8。特征不足会提前插入关键帧。
支持 `--features`、`--keyframe-gap`、`--ba-window`、`--ba-iterations`。`--no-ba` 关闭局部 BA，`--global-iterations` 用于显式开启的光度或惯性实验。
`--max-frames N` 仅供诊断，截断运行不能通过完整序列验收。

输出包含：

- `trajectory.csv`：全部有效帧的原始时间戳、物理 cam0 位姿、关键帧标记和恢复状态。
- `trajectory.tum`：同一相机轨迹的 TUM 格式，位置单位为米，四元数顺序为 xyzw。
- `run.json`：运行完成标记、参数、帧数、地图规模和总耗时。
- `global_loop_events.csv`：记录回环候选、几何验证结果、修正和融合状态。
- `async_summary.json`：记录后台回环任务、应用修正数和排空耗时。
- `progress.csv`、`progress.tum`：尚未完成最终优化时的中间结果。

评估器要求轨迹时间戳与完整 cam0 清单逐帧一致，禁止通过删除失败帧获得通过结果；
失败或未完成运行的 manifest 也不能通过。MH_01_easy 共 3682 帧，真值只覆盖其中
3638 帧，前后各 22 帧仍须输出有效位姿，但不计入精度。
真值用 `T_WC = T_WB × T_BC` 转换到物理 cam0 坐标，位置线性插值、姿态球面插值。

新目标使用参考相机累计路程上所有重叠的精确 1 m 片段，完整 MH_01_easy 有 3555 段；
平移 RMSE 必须小于 0.5%，旋转 RMSE 必须小于 0.001°/m，并要求完整输出。
参考与估计使用统一图像时间戳及相同终点插值，具体口径见上面的 1 m 实验说明。

原有诊断使用所有重叠的固定 1 秒帧对，时间误差容限 1 ms；完整 MH_01_easy 应有
3618 个有效帧对。通过条件为平移 RPE RMSE < 0.02 m、旋转 RPE RMSE < 2°，
以及全部输入帧的有效位姿覆盖率 100%。不进行尺度修正。
报告另含逐帧 RPE、P95、最大误差、SE(3) 刚体对齐后的 ATE；门限针对 RMSE，
并不表示每个相对运动误差都小于门限。

可用 evo 独立复核，20 帧对应本数据集的 1 秒：

```bash
python3 scripts/evaluate_euroc.py \
  /home/huminghao/data/euroc/MH_01_easy/mav0 \
  results/extras/keyframe_mh01/trajectory.csv \
  --export-truth results/extras/keyframe_mh01/truth_camera.tum

evo_rpe tum results/extras/keyframe_mh01/truth_camera.tum \
  results/extras/keyframe_mh01/trajectory.tum -d 20 -u f --all_pairs -r trans_part
evo_rpe tum results/extras/keyframe_mh01/truth_camera.tum \
  results/extras/keyframe_mh01/trajectory.tum -d 20 -u f --all_pairs -r angle_deg
```

测试使用：

```bash
cmake -E chdir build ctest --output-on-failure
```

上面的写法也兼容本机不支持 `ctest --test-dir` 的 CTest 3.16。
若要将真实序列加入 CTest，配置时额外传入
`-DVSLAM_EUROC_MAV0_DIR=/home/huminghao/data/euroc/MH_01_easy/mav0`，
再执行 `cmake -E chdir build ctest -R extra_euroc_acceptance --output-on-failure`。
该原有 CTest 会先运行完整定位，再检查固定 1 s 门限及完整性。
新的 1 m 门限使用上述独立距离评价器，不将当前未达标结果标成通过。默认测试不依赖外部数据集。

## 仿真离线运行

按[快速开始](../../../README.md)启用扩展构建，并先运行 01 保存数据，再在工程根目录执行：

```bash
./build/extras/vslam_keyframe_localization
```

点击 `Next_frame` 逐帧处理，或点击 `Run_all` 连续处理。界面中可调整关键帧条件和局部 BA 窗口；黄色相机为关键帧，蓝色为普通帧。

结果位于 `results/extras/vslam_keyframe_localization/`。

## 可选 ROS 输入

使用 ROS 时，先加载自己的 ROS1 环境，再启用扩展构建。普通相机可用 `--ros` 启动；输入话题等设置见程序的 `--help`。

使用 EuRoC MH_01 时，将数据放在 `data/euroc/`。启动 ROS 主节点后，在一个终端运行：

```bash
./build/extras/vslam_keyframe_localization --ros --euroc-mh01 \
  --camera-calibration data/euroc/MH_01_easy/mav0/cam0/sensor.yaml \
  --output results/extras/vslam_keyframe_localization_euroc
```

另一个终端播放：

```bash
rosbag play --clock data/euroc/MH_01_easy.bag
```


### 观测像素噪声与统计内点门限

`--left-pixel-noise SU SV RHO` 和 `--right-pixel-noise SU SV RHO` 分别设置
左右相机的水平/垂直标准差与相关系数。标准差单位是**工作图像像素**：默认
rectified 模式使用矫正图坐标，raw 模式使用原始传感器坐标。默认参数均为
`1 1 0`；标准差必须为有限正数，相关系数必须满足 `abs(RHO)<1`。
`--inlier-confidence P` 设置联合 chi² 门限的置信度，默认 `.95`，范围为 `(0,1)`。
配置在读取数据集及创建输出目录之前验证。

例如在原有命令后追加：

```bash
--left-pixel-noise 1 1.5 0.2 --right-pixel-noise 2 2 0 --inlier-confidence 0.95
```

基础协方差是 `[[SU²,RHO*SU*SV],[RHO*SU*SV,SV²]]`。已有 patch `weight`
是平方根信息，因子中只乘一次；描述信息中的有效协方差为基础协方差除以
`weight²`。同一白化矩阵作用于残差和 Jacobian，Huber 核作用于白化后的联合残差。
单目、矫正双目、原始双目的统计自由度分别为 2、3、4。矫正双目仅使用右侧 `u`，
按其边缘方差计算信息，即使前端同时记录右侧 `v` 也不添加额外残差。

该配置覆盖主要 pose tracking（包括使用同一 optimizer 的重定位精化）、同步及后台
window BA、针孔 joint BA。OpenCV RANSAC 初值生成、IMU、光度残差、回环专用残差
以及可选 local-map refinement 保持原有约定。`--visual-sigma` 仍只控制 IMU 视觉残差。
`run.json` 记录噪声版本、配置、基础协方差、置信度及适用/排除阶段。

观测描述保留实际匹配坐标，同时可给出派生源图像坐标和单位视线、映射 Jacobian
与传播协方差；派生坐标共享原测量的信息，不作为独立观测再次加入优化。
修改像素或 patch 权重后再次描述会重新计算。只有右 `u` 时不伪造完整二维源图/
视线；派生映射失败时显式缺失，不影响有效工作像素参与优化。归档二进制格式未改变。
