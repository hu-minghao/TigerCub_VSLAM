<p align="center">
  <img src="assets/logo.png" alt="TigerVSLAM 标志" width="128">
</p>

<h1 align="center">TigerVSLAM · 斑斓 VSLAM</h1>

<p align="center">
  <a href="LICENSE"><img src="https://img.shields.io/badge/license-GPLv3-blue.svg" alt="License: GPL-3.0"></a>
  <img src="https://img.shields.io/badge/C%2B%2B-17-00599C.svg" alt="C++17">
  <img src="https://img.shields.io/badge/build-CMake-064F8C.svg" alt="CMake">
</p>

TigerVSLAM 是一个基于传统多视图几何方法构建的双目视觉 SLAM 系统，采用异步前后端架构：

- **前端**使用光流进行特征点追踪，支持矫正针孔双目与原始鱼眼双目两套成像模型。
- **后端**异步执行局部 BA 与回环检测；序列结束后补检回环，只有在新增约束通过几何验证时才尝试联合优化关键帧位姿与地图点。

程序提供 Qt 桌面界面、无界面批处理、旧版仿真入口和可选 ROS1 定位入口。

本仓库主要用于对 VSLAM 感兴趣的同学学习与交流：欢迎提交 Issue 讨论算法、数据与工程实现，也欢迎通过 Pull Request 分享改进。

## 运行演示

下面的动图来自本工程 Qt 界面的实际运行录制。点击可查看对应完整 MP4。

<p align="center">
  <img src="assets/demo_mh01.gif" alt="EuRoC MH_01 矫正针孔双目运行演示" width="820">
</p>
<p align="center"><em>矫正针孔双目 · EuRoC MH_01</em> · <a href="assets/demo_mh01.mp4">完整视频</a></p>

<p align="center">
  <img src="assets/demo_corridor4.gif" alt="TUM VI corridor4 原始鱼眼双目运行演示" width="820">
</p>
<p align="center"><em>原始鱼眼双目 · TUM VI corridor4</em> · <a href="assets/demo_corridor4.mp4">完整视频</a></p>

## 精度

以下结果由本工程 GUI 输出的 `runtime_evaluation.json` 统计。RPE 使用 2 秒帧对的平移/旋转 RMSE；ATE 为轨迹位置误差，真值只参与评估，不进入估计器。

| 数据集 | 相机模型 | 帧数 | ATE | 平移 RPE | 旋转 RPE |
| --- | --- | --- | --- | --- | --- |
| EuRoC MH_01_easy | 矫正针孔双目 | 3682 | 2.06 cm | 1.85 cm | 0.12° |
| KITTI 00 | 矫正针孔双目 | 4541 | 2.15 m | —¹ | —¹ |

¹ KITTI 00 预设在该次运行中没有形成有效的 2 秒真值帧对，因此只报告 ATE。TUM VI corridor4 的真值仅覆盖部分轨迹段，未列入整体精度对比。

## 快速开始

在本工程根目录执行以下命令。已有 `build/` 目录时可以继续使用其中的 CMake 配置。

```bash
cmake -S . -B build
cmake --build build --target tiger_vslam -j4
```

可执行文件位于 `build/extras/tiger_vslam`。没有数据集时可用 `./build/extras/tiger_vslam --help` 查看全部命令行选项。下面是使用 EuRoC MH_01 前 120 帧快速验证图像读取、跟踪、建图及轨迹输出的示例。数据集需自行下载并解压，将其中的 `mav0` 目录路径传给 `--euroc-dir`。

```bash
MH01=/path/to/MH_01_easy/mav0
./build/extras/tiger_vslam \
  --euroc-dir "$MH01" --output results/mh01_smoke \
  --image-mode rectified --stereo-cycle --max-frames 120 --no-gui
```

### 构建依赖

需要 CMake 3.16+、C++17 编译器、Eigen 3.3+、OpenCV 4（含 FreeType）、Ceres、Qt 5.12+ Widgets、Pangolin、OpenGL 和线程库。默认建图还需要 FBoW 0.0.1，且 CMake 包须导出 `fbow::fbow` 目标（例如 [OpenVSLAM-Community/FBoW](https://github.com/OpenVSLAM-Community/FBoW)）。依赖安装在自定义前缀时，用 `-DCMAKE_PREFIX_PATH` 指定。中文界面使用系统 CJK 字体。

| CMake 选项 | 用途 |
| --- | --- |
| `BUILD_TESTING` | 默认开启。仅构建应用时可用 `-DBUILD_TESTING=OFF` |
| `VSLAM_EUROC_MAV0_DIR` | 指定 MH_01 的 `mav0` 目录，加入真实数据测试 |
| `VSLAM_ENABLE_FBOW` | 默认开启。关闭后可构建不依赖词典的旧版入口和相关组件 |
| `VSLAM_ENABLE_ROS` | 默认关闭。有 ROS1/catkin 环境时可开启可选定位节点 |

## 数据集与 GUI

以下命令从本工程根目录运行。EuRoC 直接读取外部 `mav0`。KITTI 00 和 corridor4 使用工程内的适配元数据，图像目录需自行准备并通过链接接入。更换数据位置时，按[数据与词典说明](data/README.md)更新路径或链接。

### EuRoC MH_01 · 矫正针孔

```bash
MH01=/path/to/MH_01_easy/mav0
./build/extras/tiger_vslam \
  --euroc-dir "$MH01" --output results/mh01 \
  --image-mode rectified --stereo-cycle --gui
```

### KITTI 00 · 矫正针孔

```bash
./build/extras/tiger_vslam \
  --euroc-dir data/adapters/kitti00/mav0 --output results/kitti00 \
  --image-mode rectified --stereo-cycle --gui
```

### TUM VI corridor4 · 原始双目鱼眼

```bash
./build/extras/tiger_vslam \
  --euroc-dir data/adapters/tumvi_corridor4/mav0 --output results/corridor4 \
  --image-mode raw --anchor-tracking --stereo-cycle --gui
```

GUI 启动后处于暂停状态。点击「运行」或按空格开始，空格也可暂停和继续。三维面板左侧的「参考」开关控制真值轨迹显示，右上角「适配视图」会退出跟随模式并适配整段轨迹。右栏显示位姿质量、局部 BA 负载、前端等待和收尾回环优化前后的精度变化。真值只用于可视化和评估。

将 `--gui` 改为 `--no-gui` 可直接运行。追加 `--max-frames 120` 可做短序列检查，追加 `--profile-frontend` 可记录分阶段耗时。常规双目建图启动时按 `--loop-vocabulary FILE`、环境变量 `VSLAM_LOOP_VOCABULARY`、相对路径 `data/vocabulary/orb_vocab.fbow` 的顺序查找词典。从其他工作目录启动时，可显式传入词典的绝对路径。

## 双目图像文件夹

使用一份相机 YAML，加左右图像目录和时间基准。默认构建包含 Qt，文件夹模式启动现有调试窗口，按空格运行。

```bash
./build/extras/tiger_vslam \
  --calibration config/mh01_stereo.yaml \
  --left-dir /path/to/left --right-dir /path/to/right \
  --timestamps /path/to/stereo.csv --output results/folders --gui --stereo-cycle
```

时间戳表使用 `timestamp_ns,filename` 两列，文件名应在左右目录中都存在，时间戳严格递增。只有固定帧率时，使用 `--fps 20`，左右目录按同名文件配对并按文件名字典序读取，帧编号应补齐前导零。鱼眼示例标定见 [corridor4](config/corridor4_stereo.yaml)。YAML 的 `T_body_from_cam0` 和 `T_body_from_cam1` 将相机坐标转换到机体坐标，配置按四行四列填写，也兼容旧版按行展开的一维外参。

加 `--no-gui` 可批处理。使用 `-DVSLAM_ENABLE_QT_GUI=OFF -DVSLAM_ENABLE_LEGACY=OFF` 构建时，图像文件夹、EuRoC 和算法库可在没有 Qt 或 Pangolin 的环境使用。

## ROS1 双目 bag 与 RViz

```bash
source /opt/ros/noetic/setup.bash
cmake -S . -B build-ros -DVSLAM_ENABLE_ROS=ON -DVSLAM_ENABLE_QT_GUI=OFF \
  -DVSLAM_ENABLE_LEGACY=OFF
cmake --build build-ros --target tiger_vslam_ros -j4
source build-ros/devel/setup.bash
export ROS_PACKAGE_PATH="$PWD:$ROS_PACKAGE_PATH"
roslaunch tiger_vslam tiger_vslam_bag.launch \
  bag:=/path/to/MH_01_easy.bag calibration:="$PWD/config/mh01_stereo.yaml" \
  output:="$PWD/results/mh01_bag"
```

节点从 bag 中读取左右图像，使用图像消息头时间配对。默认主题为 `/cam0/image_raw` 和 `/cam1/image_raw`，可通过 `left_topic:=…`、`right_topic:=…` 修改。同步容差默认为零，可用 `sync_tolerance_ms:=…` 设置。RViz 显示地图位姿、轨迹、点云和 TF，可加 `rviz:=false` 做无窗口回放。使用 `playback_rate:=0` 取消回放限速，`max_frames:=40` 可作短序列检查。`VSLAM_ENABLE_RVIZ=OFF` 可省去 RViz 配置安装，此时运行时传 `rviz:=false`。

RViz 预设还会显示当前相机视锥、三路诊断图像和已接受的回环连线。

| ROS 话题 | 显示 |
| --- | --- |
| `/tiger_vslam/feature_tracking` | 当前左图特征和短尾迹。白圈表示新点，叉号表示被拒绝的候选，灰圈表示失跟前位置 |
| `/tiger_vslam/stereo_matches` | 同帧左图与右图之间的实际匹配点和连线，鱼眼保留实际的右图纵坐标 |
| `/tiger_vslam/loop_matches` | 历史和当前关键帧的几何内点、验收阶段与内点数 |
| `/tiger_vslam/camera_frustum` | 物理左相机的视锥，前框左上的小方形标出图像朝向 |
| `/tiger_vslam/loop_edges` | 三维地图上已接受的回环关键帧连线 |

追踪和双目诊断图像默认最多发布 10 Hz，可用 `image_rate:=5` 调整。回环图在产生带匹配像素的事件时更新。加 `publish_images:=false` 可关闭三路图像，同时保留轨迹、点云和回环连线。

### KITTI 00 · ROS1

在加载同一 ROS1 构建环境后，用 KITTI 00 预设启动。

```bash
roslaunch tiger_vslam tiger_vslam_kitti00.launch \
  bag:=/path/to/kitti_00.bag output:="$PWD/results/kitti00_bag"
```

预设使用 `/camera/left/image_raw` 和 `/camera/right/image_raw`，以及 [KITTI 00 左右灰度相机标定](config/kitti00_stereo.yaml)。输出位姿以物理左相机为机体参考系。RViz 使用上述通用预设，可照常显示诊断图像和地图。其他序列可用通用启动文件，传入该序列对应的标定和话题。

若 `kitti_00.bag` 的第一对图像记录时间为 0，Noetic C++ rosbag 读取器会跳过它，此时该示例 bag 从 0.103735900 s 开始处理，指数得到 4540 对图像。其余图像保留原始消息头时间戳。可用 `max_frames:=120 rviz:=false playback_rate:=0` 做无界面短测。

## Docker

仓库根目录提供 `Dockerfile`，镜像内已编译 TigerVSLAM、FBoW、Qt 界面及运行依赖，可直接挂载数据集运行。

```bash
docker build -t tiger-vslam .
```

无界面运行（将数据集目录挂载进容器）：

```bash
docker run --rm \
  -v /path/to/MH_01_easy:/data/MH_01_easy:ro \
  tiger-vslam \
  --euroc-dir /data/MH_01_easy/mav0 \
  --output /tmp/mh01 --image-mode rectified --stereo-cycle --no-gui
```

原始鱼眼序列：

```bash
docker run --rm \
  -v /path/to/corridor4:/data/corridor4:ro \
  tiger-vslam \
  --euroc-dir /data/corridor4/mav0 \
  --output /tmp/corridor4 --image-mode raw --anchor-tracking --stereo-cycle --no-gui
```

在 Linux 主机上运行 GUI，需要转发 X11：

```bash
xhost +local:docker
docker run --rm -e DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix \
  -v /path/to/MH_01_easy:/data/MH_01_easy:ro \
  tiger-vslam --euroc-dir /data/MH_01_easy/mav0 \
  --output /tmp/mh01 --image-mode rectified --stereo-cycle --gui
```

## 算法库与日志

安装后可用 `find_package(TigerVSLAM CONFIG REQUIRED)` 并链接 `TigerVSLAM::core`。应用通过 `tiger_vslam/stereo.h` 的 `StereoSequence` 和 `RunStereo` 传入时间戳、双目图像和标定，可订阅帧、跟踪、地图与回环事件。样例文件入口见 [stereo_input.h](include/tiger_vslam/stereo_input.h)。

运行日志写入输出目录的 `run.log`。文件模式用 `--log-level debug`，ROS1 用 `log_level:=debug`。DEBUG 记录时间戳、机体地图位姿、左右观测、内点、关键帧、局部 BA 状态和前端等待耗时，回环事件记录对应帧与处理结果。CSV 和 JSON 仍可用于逐帧诊断。

## 输出和验收

| 输出 | 用途 |
| --- | --- |
| `trajectory.csv`、`trajectory.tum` | 最终估计轨迹 |
| `progress.csv`、`progress.tum` | 运行进度轨迹，收尾前保存补检基线 |
| `run.json`、`final_loop_refinement.json` | 运行完成状态，以及适用时的收尾回环补检和优化报告 |
| `runtime_evaluation.json` | GUI 运行结束后的精度摘要 |
| `frontend_stages.csv`、`frontend_waits.csv` | 启用 `--profile-frontend` 后的阶段耗时与等待诊断 |
| `online_poses.csv` | 启用 `--record-online-odometry` 后记录连续里程计位姿与地图修正位姿 |

测试需要 Python 3、NumPy 和 SciPy。在工程根目录完整编译后运行 CTest。

```bash
cmake -S . -B build -DBUILD_TESTING=ON
cmake --build build -j4
(cd build && ctest --output-on-failure)
```

为 CMake 添加 `-DVSLAM_EUROC_MAV0_DIR=/path/to/MH_01_easy/mav0` 后，CTest 还会注册 MH_01 的 GUI、全序列和精度回归。安装 clang-format 后可运行 `cmake --build build --target format-check`。

对完整 MH_01 轨迹可直接运行独立评价器。该脚本默认计算 1 秒 RPE，GUI 的 RPE 面板使用 2 秒帧对。鱼眼 corridor4 的正式评估需按 `state_groundtruth_estimate0/coverage.csv` 使用分段真值。

```bash
python3 scripts/evaluate_euroc.py \
  /path/to/MH_01_easy/mav0 results/mh01/trajectory.csv
```

## 工程目录

| 位置 | 内容 |
| --- | --- |
| `src/app/`、`src/pipeline/` | 命令行入口、帧级流程、收尾调度及运行遥测 |
| `src/camera/`、`src/frontend/` | 相机几何、观测契约、针孔和原始鱼眼跟踪 |
| `src/local_mapping/`、`src/map/` | 局部 BA、关键帧和地图点生命周期、地图版本及观测索引 |
| `src/loop/`、`src/optimization/` | 在线回环、位姿图、收尾联合优化及可选惯性和光度优化 |
| `src/visualization/`、`src/io/`、`src/legacy/` | Qt 调试界面、数据读取、地图导出、仿真和 ROS1 入口 |
| `include/tiger_vslam/` | C++ 头文件，使用 `tiger_vslam/…` 引用 |
| `cmake/`、`tests/` | 构建目标、自动化测试、夹具及仿真数据生成器 |
| `data/`、`scripts/`、`launch/` | 回环词典、数据集适配元数据、评估和校准脚本、ROS1 启动文件 |
| `assets/`、`resources/` | 标志、运行演示动图/视频和 Qt 资源 |
| `Dockerfile`、`.dockerignore` | 可直接构建和运行本工程的容器镜像 |

旧版单目定位也使用 ROS1 包名 `tiger_vslam`。`roslaunch tiger_vslam tiger_vslam.launch` 启动定位节点。播放 MH_01 ROS bag 时，使用 `roslaunch tiger_vslam euroc_mh01.launch bag:=… camera_calibration:=…`。

## 许可证

TigerVSLAM 以 [GNU General Public License v3.0](LICENSE) 发布。你可以自由使用、修改和分发本项目，但对外分发衍生作品时必须同样以 GPL-3.0 开放源代码并提供完整对应源码。

项目依赖的第三方库保留各自许可证：OpenCV（Apache-2.0）、Eigen（MPL-2.0）、Ceres Solver（BSD-3-Clause）、Qt（LGPL-3.0）、Pangolin（MIT）、FBoW（MIT）和 yaml-cpp（MIT）。Qt 以动态链接方式使用，分发二进制时请同时遵守 LGPL 的相关要求。

## 引用与致谢

如果 TigerVSLAM 对你的研究或产品有帮助，欢迎在成果中注明项目名称与仓库地址。项目中的相机模型、回环与优化流程参考了公开的视觉 SLAM 文献与开源实现，相关出处见[算法架构与原始鱼眼流程](docs/architecture/algorithm-flow.md)。

[算法架构与原始鱼眼流程](docs/architecture/algorithm-flow.md)

独立工程以原仓库提交 `d2823f6` 为提取基线。[源码迁移清单](docs/source-inventory.tsv)记录原始及当前位置。[前后端分离设计方案](docs/design/VSLAM前后端分离工程设计方案.md)及阶段记录保留了当时的路径和实验条件。
