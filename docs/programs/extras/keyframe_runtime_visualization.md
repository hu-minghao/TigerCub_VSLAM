# 双目关键帧 VSLAM 运行时可视化

## 启动

在工程根目录执行：

```bash
cmake -S . -B build -DVSLAM_BUILD_EXTRAS=ON
cmake --build build --target format
cmake --build build --target format-check
cmake --build build --target vslam_keyframe_localization -j3

./build/extras/vslam_keyframe_localization \
  --euroc-dir /home/huminghao/data/euroc/MH_01_easy/mav0 \
  --output results/extras/keyframe_mh01_gui \
  --gui \
  --frontend-threads 4 --backend-threads 2
```

默认使用 4 个前端特征线程和 2 个后台回环线程。若桌面延迟优先，可加
`--backend-threads 1`。常规建图启动时会检查 FBoW 和回环词典。可用
`--loop-vocabulary FILE` 或 `VSLAM_LOOP_VOCABULARY` 指定词典。
[异步双目回环](async_stereo_loop.md)。

需要本地桌面环境。默认暂停，点击底部“运行”或“单步”开始。
使用 `--no-gui` 或省略 `--gui` 可以无窗口运行，使用同一套回环配置。

## 布局与操作

| 区域 | 内容 |
|---|---|
| 左上 | 左相机的时间域特征追踪，显示最近 3 帧的短尾迹 |
| 左下 | 同一帧的左右校正图像及双目匹配，同时展示，不需要切换页签 |
| 中间 | 三维轨迹、稀疏地图、当前相机、关键帧及动捕轨迹 |
| 最右 | RPE/ATE 数值、跟踪与地图统计、计算性能、误差和耗时曲线 |
| 底部 | 运行、暂停、单步、重新开始、保存地图、速度、地图显示控制和色阶上限 |

左右栏和上下图像区域均可拖动分隔线调整大小。指标较多时，右栏可滚动。
界面仅保留简短标题、数值与单位；操作说明、图例解释及详细跟踪计数通过悬停提示查看。

- 运行：按原始时间戳顺序处理全部图像。
- 暂停：当前帧结束后停下。
- 单步：暂停时处理一帧。
- 重新开始：取消当前运行，清空地图、特征历史、指标和随机数状态，回到第一帧前暂停。
- 保存位姿/点云：暂停在帧边界或完整结束后启用；选择目录后写当前地图的 `poses.tum` 和 `points.pcd`。跑步中暂停保存的是不完整地图。
- 保存描述子地图：暂停在帧边界或完整结束后启用；同一目录写 `poses.tum`、`points.pcd`、`keyframes.bin`、`bow.bin`、`meta.json`。默认 BoW 词典可由 `--map-vocabulary`/`--loop-vocabulary` 覆盖。
- 速度：0.25×、0.5×、1×、2×或最快。计算能力不足时会低于目标速度；算法不跳帧。
- 三维视图：左键旋转、右键平移、滚轮缩放、双击适配；可跟随当前相机。
- 地图与动捕勾选框：只改变显示；不改变定位计算。

重新开始会重新使用命令行指定的输出目录。要保留不同运行的结果，请使用不同目录。
关闭窗口会结束当前工作线程；未完成的轨迹保留为中间进度，不能用于通过完整验收。

## 特征颜色与符号

颜色由连续成功追踪的**图像时间**决定，蓝 → 青 → 黄 → 红。
默认 0–5 秒，超过上限饱和为红色；底部可调整色阶上限。
暂停时间、运行速度和界面刷新率不参与计时。追踪中断后，即使再次使用同一地图点 ID，连续时长也重新从零开始。
诊断历史仍缓存最近 10 帧；默认绘制最近 3 帧，最长 20 屏幕像素。
通过 10×8 网格，每格选择一条代表尾迹，总计最多 80 条；旧线渐淡，全部当前特征点仍显示。
底部“尾迹”可关闭连线；这些显示限制不影响颜色累计时长或算法跟踪。

- 实心点与尾迹：当前有效观测，颜色表示连续时长。
- 白色外圈：新加入当前连续追踪的特征。
- 叉号：有当前 LK 候选位置，但被几何筛选剔除。
- 灰色空圈：时间域追踪失败，标记**上一帧最后已知位置**，不表示该点在当前图像中被成功定位。

左右匹配使用同一特征的颜色。保留全部有效匹配点，为避免连线遮挡图像，连接线最多均匀抽样 120 对。
右图坐标来自实际双目 LK 结果，包含右侧纵坐标；没有把右侧纵坐标强制画到左侧极线上。

## 指标定义

### 精度

真值从数据集的 `state_groundtruth_estimate0/data.csv` 读取，由独立评价模块使用。
定位前端、PnP、局部 BA、回环与重定位均不接收真值。
真值文件缺失或无效时，窗口继续运行，精度显示 N/A 并说明原因。

- 主指标：累计真值覆盖区间中固定 **1 秒**帧对的平移 RPE RMSE（cm）与旋转 RPE RMSE（°）。
- 时间匹配：最接近 1 秒的帧对，误差容限 1 ms。
- ATE：仅进行 SE(3) 刚体对齐，显示 cm，不拟合尺度。
- 姿态：与轨迹文件一致，使用物理 cam0 坐标；动捕通过 `T_WB × T_BC` 转换。
- 真值插值：位置线性插值，旋转 SLERP；不外推真值范围之外的帧。
- 尚无 1 秒有效帧对时，RPE 显示 N/A，不把零个样本解释为零误差。
- 三维动捕轨迹经过相同刚体对齐，显示在估计地图中；不影响估计轨迹。

运行中标注“当前估计”，误差曲线按当前历史位姿重新评价。
局部 BA 和回环可更新历史位姿。数据结束并排空后台任务后，重新计算历史轨迹指标，标注“最终结果”。
RPE 图中淡线显示**各帧对误差**，蓝色实线显示**累计 RMSE**，每张图下方显示对应数值。
横向虚线给出 2 cm / 2° 的 RMSE 验收参考。
单个帧对越线并不等于 RMSE 不达标。
`--max-frames` 的截断运行会显示“截断”，不作完整序列验收。

### 跟踪与性能

- 当前观测：补点及局部 BA 筛选之后当前帧保留的观测数。
- 双目：其中具有有效左右匹配的观测数。
- 新增：当前帧向地图新增的三维点数。
- PnP 输入：位姿求解前的候选数。
- RANSAC：PnP 的 RANSAC 内点数。
- 精化内点：位姿精化后、补点前保留的候选数。
- 内点率：精化内点 / PnP 输入；第一帧没有 PnP，显示 N/A。
- 单帧耗时：读取、跟踪、求解、补点、局部 BA 和关键帧记录，不包含暂停、播放限速及可视化评价。
- 计算 FPS：上述逐帧计算累计吞吐率。
- 显示 FPS：界面实际接收不同帧的刷新率，可能低于算法吞吐率。

最终精化阶段的 PnP/单帧统计仍指向最后一帧的**在线跟踪阶段**；最终位姿和精度指标则使用最终地图重新计算。

## 实现边界

`ProcessEuroc` 保留顺序执行的原有算法，通过 `PipelineHooks` 在帧边界、优化迭代和结束时通知控制器。
控制器使用一个处理线程，Qt 只在主线程绘制。暂停、步进、重启由互斥锁和条件变量协调。

```mermaid
flowchart LR
  Images[双目图像与标定] --> Pipeline[顺序处理与 BA]
  Pipeline --> Hooks[只读诊断回调]
  Hooks --> Recorder[图像副本 / 特征历史 / 轨迹快照]
  Truth[动捕真值] --> Evaluator[独立运行时评价]
  Recorder --> Evaluator
  Evaluator --> Snapshot[不可变快照]
  Snapshot --> Qt[Qt 主线程显示]
  Controls[底部运行控制] --> Gate[帧与迭代边界控制]
  Gate --> Pipeline
```

图像绘制只使用独立副本，避免 `cv::Mat` 浅拷贝导致下一帧 LK 输入被画点污染。
颜色映射为确定性函数，不调用 OpenCV 的全局随机数发生器。
工作线程每次启动都设置与无窗口运行一致的 RANSAC 随机种子。

每个算法帧都处理并累计诊断信息，界面每 33 ms 消费最新快照；界面繁忙时可以省略中间显示帧，但不省略算法帧。
稀疏地图最多显示约 6000 点，此抽样仅用于绘图，优化地图仍保留全部点。
当前图像不接触 BA 中可变的地图容器；界面也不持有算法容器的裸指针。

源码职责：

| 文件 | 职责 |
|---|---|
| `euroc_pipeline.cpp` / `euroc_cli.cpp` | 算法与运行入口，GUI/无窗口分发 |
| `runtime_data.h/.cpp` | 只读回调、特征历史、不可变显示快照、位姿与1秒运动统计 |
| `runtime_resources.h/.cpp` | 当前进程 CPU、RSS 与峰值内存采样 |
| `runtime_metrics.h/.cpp` | 动捕读取、坐标转换、1 s RPE、SE3 ATE |
| `runtime_controller.h/.cpp` | 工作线程与运行状态控制 |
| `runtime_window.h/.cpp` | 用户确认的整体布局及控制连接 |
| `runtime_feature_view.cpp` | 追踪与双目图像绘制、时长色阶 |
| `runtime_trajectory_view.cpp` | 三维轨迹、地图及相机交互 |
| `runtime_metric_plot.cpp` | 指标与性能曲线 |

## 输出与验证

保留原有 `trajectory.csv`、`trajectory.tum`、`run.json`、中间进度文件。
GUI 完成后额外输出 `runtime_evaluation.json`，用于复核右侧最终数值。
完整精度结论仍使用独立 Python 评价器：

```bash
python3 scripts/evaluate_euroc.py \
  /home/huminghao/data/euroc/MH_01_easy/mav0 \
  results/extras/keyframe_mh01_gui/trajectory.csv \
  --output results/extras/keyframe_mh01_gui/evaluation.json

cmake -E chdir build ctest -R 'extra_runtime|extra_stereo' --output-on-failure
```

模型测试覆盖真值坐标转换、插值、刚体对齐、尺度/旋转漂移、无有效帧对、颜色与连续时长、显示不修改图像。
真实数据交互测试验证暂停、单步、运行中重启、布局位置、最终刷新，以及 GUI 与无窗口轨迹逐帧一致。

完整 GUI/无窗口对照可运行下面的测试程序（最后的 `0` 表示全部帧）：

```bash
QT_QPA_PLATFORM=offscreen XDG_RUNTIME_DIR="$PWD/build/qt_runtime" \
  ./build/test_bins/extra_runtime_integration_test \
  /home/huminghao/data/euroc/MH_01_easy/mav0 \
  results/extras/keyframe_runtime_validation 0

python3 tests/keyframe_runtime_evaluation_test.py \
  /home/huminghao/data/euroc/MH_01_easy/mav0 \
  results/extras/keyframe_runtime_validation/gui
```

该测试会先执行真实 Qt 控件交互与 GUI 完整处理，再执行无窗口完整处理，
逐帧比较时间戳、位姿、观测数和状态；因此耗时约为两次序列运行。
输出根目录下的 `runtime.png` 为最终窗口截图，`gui/` 与 `headless/` 分别保留两次结果。
三维视图采用可交互的正交投影，不进行三维遮挡剔除。

## 本机验证记录（2026-10-17）

完整 Qt 运行已输出全部 3682 帧；真值覆盖 3638 帧，有效 1 秒帧对 3618 个。
独立 Python 评价器与界面 C++ 评价器一致：

| 指标 | 完整 GUI 运行结果 | 要求 |
|---|---:|---:|
| 1 s 平移 RPE RMSE | 1.151985 cm | < 2 cm |
| 1 s 旋转 RPE RMSE | 0.084802° | < 2° |
| ATE（SE3） | 6.888431 cm | 单独报告 |
| 输出有效帧 | 3682 / 3682 | 全部帧 |

与可视化改造前已验证的 MH_01 轨迹相比，所有时间戳和状态一致，
七个位姿分量的最大绝对差为 `1.69e-11`，属于优化器浮点运算误差。
原有精度没有因为可视化而改变；本次工作未修改定位门限或引入真值约束。

验证还包括：95 项常规 CTest 全部通过；禁用 ROS、开启 warnings-as-errors 的构建与相关模型测试通过；
真实数据下的运行/暂停/单步/运行中重启，以及全局 BA 暂停和步进均通过。

本机生成物（位于忽略的结果目录）：

- [完整窗口截图](../../../results/extras/keyframe_runtime_validation/runtime.png)
- [完整 GUI 独立评价](../../../results/extras/keyframe_runtime_validation/gui/evaluation.json)
- [界面评价数值](../../../results/extras/keyframe_runtime_validation/gui/runtime_evaluation.json)
- [与原有验证轨迹对照](../../../results/extras/keyframe_runtime_validation/previous_result_comparison.json)

完整无窗口对照也已通过独立精度验收。GUI/无窗口两次运行的 3682 个时间戳、
有效标记、关键帧标记、状态和观测数全部一致；七个位姿分量最大差为 `2.00e-11`。
对照过程包含相同的全局 BA 与普通帧最终精化。
详细记录见 [逐帧对照](../../../results/extras/keyframe_runtime_validation/gui_headless_comparison.json)、
[完整运行日志](../../../results/extras/keyframe_runtime_validation/full_run.log)、
[无窗口独立评价](../../../results/extras/keyframe_runtime_validation/headless/evaluation.json) 和
[95 项 CTest 日志](../../../results/extras/keyframe_runtime_validation/tests.log)。

## 尾迹与文字精简（2026-10-17）

修复了尾迹绘制继承特征点填充画刷、在转弯时填出大块色面的显示问题。
尾迹改为仅绘制渐淡线段，最近 3 帧、最长 20 屏幕像素、网格选取最多 80 条；
保留全部当前特征点与追踪时长颜色，并增加底部“尾迹”开关。
界面去掉副标题、长段说明和常驻操作提示，详细说明改为悬停提示。

选用 MH_01 第 284 帧（从零计数，相邻帧旋转约 2.54°）的相同图像与特征数据作对比，
335 个有效观测全部保留，760×540 窗口图像区的彩色覆盖像素从 97301 降至 7814，约减少 92%。
该数字仅描述此转弯帧的显示覆盖，未改变算法特征数量、轨迹或精度评价。

- [修改前](../../../results/extras/keyframe_tail_refinement/turn_before.png)
- [修改后](../../../results/extras/keyframe_tail_refinement/turn_after.png)
- [尾迹关闭](../../../results/extras/keyframe_tail_refinement/turn_tails_off.png)
- [精简后的完整窗口](../../../results/extras/keyframe_tail_refinement/runtime.png)
- [图像覆盖对比记录](../../../results/extras/keyframe_tail_refinement/comparison.json)

本轮格式化、格式检查、编译和 4 项相关 CTest 通过，包含真实数据 80 帧的运行控制、
GUI/无窗口轨迹对照和独立评价器一致性核对。定位与评价算法源码未修改。


## 当前位姿、运动与资源统计（2026-10-17）

右侧保留紧凑数值行，说明通过悬停查看：

| 显示 | 定义 |
|---|---|
| XYZ (m) | 物理左相机 cam0 在 SLAM 地图坐标系中的位置，与 CSV/TUM 导出一致 |
| RPY (°) | 相机到地图的旋转，R_WC = Rz(Yaw) Ry(Pitch) Rx(Roll)；俯仰±90°时约定 Roll=0 |
| 追踪 / 观测 | 当前有效观测中连续跨帧追踪数 / 当前有效观测总数；追踪数不含本帧补点、剔除及失跟点 |
| 近1 s 路程 | 最近1秒估计轨迹各段长度之和，单位 m |
| 近1 s 位移 | 当前位置与1秒前位置之间的直线距离，单位 m |
| 近1 s 转角 | 当前姿态相对于1秒前姿态的旋转主角度，范围0–180°，不是各段转角累加 |
| CPU (%) | 当前进程所有线程占用；100%表示一个逻辑核心，多线程可超过100% |
| 内存 (MiB) | 当前驻留内存 RSS；峰值 VmHWM 通过悬停查看 |

位姿与运动完全来自估计轨迹，不需要动捕真值。
近1秒窗口按纳秒图像时间戳确定，边界位置线性插值、旋转 SLERP；不足1秒显示 N/A。
暂停与播放速度不改变运动窗口；后台任务排空后，按最终历史轨迹重算当前位姿和运动。
因此，来回运动可以具有较长路程但净位移很小；原地转一整圈后，首尾相对转角也可以接近零。

资源采样读取 Linux `/proc/self/stat` 与 `/proc/self/status`，使用单调时钟计算 CPU 时间差，约每秒更新。
首次采样只显示内存，建立时间基线后显示 CPU；不可用项显示 N/A。
资源更新不依赖新图像快照，因此开始前、暂停、全局优化和结束后的窗口均继续更新。
RSS 包含定位与 Qt 界面，不等于只统计地图数据。

新增验证覆盖非均匀时间戳的1秒边界插值、闭合路径与净位移区别、Yaw跨±180°、RPY奇异位姿、
首帧追踪计数、最终优化后的刷新、进程 CPU 与独立进程时钟的对照，以及暂停时资源持续更新。


本轮验证：格式化与检查、主程序和模型/交互测试编译通过，ROS 关闭且 warnings-as-errors 的构建通过。
4 项相关 CTest 通过，包括 80 帧 GUI/无窗口输出一致及独立 RPE/ATE 核对；新增模型用例也全部通过。
将该次最终轨迹交由 CSV/SciPy 独立计算，近1秒路程为 `0.5127902363 m`、净位移为 `0.1253440691 m`、
相对转角为 `1.083637637°`，与界面显示 `0.513 m / 0.125 m / 1.084°` 一致。

- [新增统计后的窗口截图](../../../results/extras/keyframe_runtime_stats/runtime.png)
- [本轮相关测试日志](../../../results/extras/keyframe_runtime_stats/tests.log)
- [新增模型验证日志](../../../results/extras/keyframe_runtime_stats/model_tests.log)


## RMSE 曲线与精化前后对比（2026-10-17）

两张 RPE 图保留平移（cm）、旋转（°）各自的单位和纵轴。
淡线是原有的固定1秒帧对误差；蓝色实线为按图像时间累计的 RMSE：
截至当前曲线时刻的所有有效1秒帧对，先对误差平方求平均，再开平方。
每张曲线下方直接显示对应 RMSE，顶部不再重复这两个数值，只保留 ATE 与验收状态。
曲线最后一个点与下方数值一致；没有有效帧对时显示 N/A。
回环与局部 BA 排空后，曲线根据最终轨迹重新计算。

最后一帧在线处理结束时的位姿快照保留为“精化前”，它已包含在线局部 BA，可与队列排空后的最终结果对照。
最终精化完成后：

- 橙色虚线：精化前完整轨迹。
- 青色实线：精化后完整轨迹。
- 灰色虚线：动捕参考轨迹。

前后估计轨迹直接使用相同的 SLAM 地图坐标，不单独平移、旋转或拟合尺度。
底部“精化前 / 精化后”可分别切换图层，精化前的对比开关仅在结果完成后可用。
精化后图层还包含最终关键帧和当前相机；地图及动捕显示仍可分别控制。
重新开始会清空旧的对比轨迹与 RMSE 显示，在线跟踪期间始终显示当前轨迹。

新增验证包括：变化误差的累计平方均值、曲线端点与指标一致、真实数据精化前快照冻结、
相同时间戳的前后轨迹、图层切换改变绘制结果，以及完成后重新开始清理旧图层与指标。

本轮格式化、格式检查、编译与 4 项相关测试全部通过，关闭 ROS 的 warnings-as-errors 构建通过。
另用此前保存的完整 3682 帧结果回放新界面，将 3618 个累计 RMSE 点与独立 Python 计算逐点比较，
最大差异为 `4.67e-12`。此回放验证曲线和绘制，不代表当前源码重新运行后的精度结果。
精化前后轨迹接近时，橙色细虚线叠加在青色实线上；切换图层保持观察视角。

- [本轮完整窗口截图](../../../results/extras/keyframe_refinement_comparison/runtime.png)
- [完整轨迹与 RMSE 回放](../../../results/extras/keyframe_refinement_comparison/full_comparison.png)
- [曲线独立核对结果](../../../results/extras/keyframe_refinement_comparison/curve_validation.json)
- [相关测试日志](../../../results/extras/keyframe_refinement_comparison/tests.log)
