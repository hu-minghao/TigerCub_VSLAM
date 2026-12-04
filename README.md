# 双目关键帧 VSLAM

独立 CMake 工程。矫正针孔双目与原始鱼眼双目分别处理各自的图像和观测，复用局部建图、异步回环和位姿输出后端。序列结束后补检回环，有新增约束通过验证时才尝试联合优化关键帧位姿与地图点。程序提供 Qt 桌面界面、无界面运行、旧版仿真入口和可选 ROS1 定位入口。

## 快速开始

在本工程根目录执行以下命令。已有 `build/` 目录时可以继续使用其中的 CMake 配置。

```bash
cmake -S . -B build
cmake --build build --target vslam_keyframe_localization -j4
```

可执行文件位于 `build/extras/vslam_keyframe_localization`。本机可用 MH_01 前 120 帧快速验证图像读取、跟踪、建图及轨迹输出。

```bash
MH01=/home/huminghao/data/euroc/MH_01_easy/mav0
./build/extras/vslam_keyframe_localization \
  --euroc-dir "$MH01" --output results/mh01_smoke \
  --image-mode rectified --stereo-cycle --max-frames 120 --no-gui
```

### 构建依赖

需要 CMake 3.16+、C++17 编译器、Eigen 3.3+、OpenCV 4（含 FreeType）、Ceres、Qt 5.12+ Widgets、Pangolin、OpenGL 和线程库。默认建图还需要 FBoW 0.0.1，CMake 包须提供 `fbow::fbow`。依赖安装在自定义前缀时，用 `-DCMAKE_PREFIX_PATH` 指定。中文界面使用系统 CJK 字体。

| CMake 选项 | 用途 |
| --- | --- |
| `BUILD_TESTING` | 默认开启。仅构建应用时可用 `-DBUILD_TESTING=OFF` |
| `VSLAM_EUROC_MAV0_DIR` | 指定 MH_01 的 `mav0` 目录，加入真实数据测试 |
| `VSLAM_ENABLE_FBOW` | 默认开启。关闭后可构建不依赖词典的旧版入口和相关组件 |
| `VSLAM_ENABLE_ROS` | 默认关闭。有 ROS1/catkin 环境时可开启可选定位节点 |

## 数据集与 GUI

以下命令从本工程根目录运行。EuRoC 直接读取外部 `mav0`，KITTI 00 和 corridor4 使用工程内的适配元数据及本地图像链接。更换数据位置时，按[数据与词典说明](data/README.md)更新路径或链接。

### EuRoC MH_01 · 矫正针孔

```bash
MH01=/home/huminghao/data/euroc/MH_01_easy/mav0
./build/extras/vslam_keyframe_localization \
  --euroc-dir "$MH01" --output results/mh01 \
  --image-mode rectified --stereo-cycle --gui
```

### KITTI 00 · 矫正针孔

```bash
./build/extras/vslam_keyframe_localization \
  --euroc-dir data/adapters/kitti00/mav0 --output results/kitti00 \
  --image-mode rectified --stereo-cycle --gui
```

### TUM VI corridor4 · 原始双目鱼眼

```bash
./build/extras/vslam_keyframe_localization \
  --euroc-dir data/adapters/tumvi_corridor4/mav0 --output results/corridor4 \
  --image-mode raw --anchor-tracking --stereo-cycle --gui
```

GUI 启动后处于暂停状态。点击「运行」或按空格开始，空格也可暂停和继续。三维面板左侧的「参考」开关控制真值轨迹显示，右上角「适配视图」会退出跟随模式并适配整段轨迹。右栏显示位姿质量、局部 BA 负载、前端等待和收尾回环优化前后的精度变化。真值只用于可视化和评估。

将 `--gui` 改为 `--no-gui` 可直接运行。追加 `--max-frames 120` 可做短序列检查，追加 `--profile-frontend` 可记录分阶段耗时。常规双目建图启动时按 `--loop-vocabulary FILE`、环境变量 `VSLAM_LOOP_VOCABULARY`、相对路径 `data/vocabulary/orb_vocab.fbow` 的顺序查找词典。从其他工作目录启动时，可显式传入词典的绝对路径。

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

为 CMake 添加 `-DVSLAM_EUROC_MAV0_DIR=/home/huminghao/data/euroc/MH_01_easy/mav0` 后，CTest 还会注册 MH_01 的 GUI、全序列和精度回归。安装 clang-format 后可运行 `cmake --build build --target format-check`。

对完整 MH_01 轨迹可直接运行独立评价器。该脚本默认计算 1 秒 RPE，GUI 的 RPE 面板使用 2 秒帧对。鱼眼 corridor4 的正式评估需按 `state_groundtruth_estimate0/coverage.csv` 使用分段真值。

```bash
python3 scripts/evaluate_euroc.py \
  /home/huminghao/data/euroc/MH_01_easy/mav0 results/mh01/trajectory.csv
```

## 工程目录

| 位置 | 内容 |
| --- | --- |
| `src/app/`、`src/pipeline/` | 命令行入口、帧级流程、收尾调度及运行遥测 |
| `src/camera/`、`src/frontend/` | 相机几何、观测契约、针孔和原始鱼眼跟踪 |
| `src/local_mapping/`、`src/map/` | 局部 BA、关键帧和地图点生命周期、地图版本及观测索引 |
| `src/loop/`、`src/optimization/` | 在线回环、位姿图、收尾联合优化及可选惯性和光度优化 |
| `src/visualization/`、`src/io/`、`src/legacy/` | Qt 调试界面、数据读取、地图导出、仿真和 ROS1 入口 |
| `include/extras/vslam_keyframe_localization/` | C++ 头文件，沿用原有 include 路径 |
| `cmake/`、`tests/` | 构建目标、自动化测试、夹具及仿真数据生成器 |
| `data/`、`scripts/`、`launch/` | 回环词典、数据集适配元数据、评估和校准脚本、ROS1 启动文件 |

ROS1 的入口在 [launch/](launch/)。播放 MH_01 ROS bag 时，通过 `bag:=… camera_calibration:=…` 指定 bag 与标定文件。

独立工程以原仓库提交 `d2823f6` 为提取基线。[源码迁移清单](docs/source-inventory.tsv)记录原始及当前位置。[前后端分离设计方案](docs/design/VSLAM前后端分离工程设计方案.md)及阶段记录保留了当时的路径和实验条件。
