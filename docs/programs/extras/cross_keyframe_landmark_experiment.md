# 跨关键帧建点实验

本次实验在同一段真实双目数据上验证两件事。第一，局部地图异步计算跨帧候选能减少前端等待多少。第二，在 LK 优先、ORB 补点的策略下，两路各有多少点最终写入地图。

## 建点流程

1. 局部地图先接收高质量双目点，保留弱双目候选的左图像素供跨帧建点使用。第一帧沿用双目初始化。
2. 后台任务读取近期关键帧的图像、位姿和观测。LK 从历史帧已有角点出发，双向跟踪到当前帧。两帧三角化通过后，把三维候选投到中间关键帧，用投影位置初始化 LK，取得第三帧的实测像素并验证重投影误差。
3. LK 未用完每个关键帧共享的 8 个名额时，ORB 在剩余未占用区域内最多尝试两个历史参考帧。历史帧与当前帧、历史帧与中间帧分别做双向汉明最近邻匹配，两个方向都需通过距离上限 50 和最近邻比值 0.75，再检查三视图几何。
4. 局部地图收到后台结果后，用最新位姿重新检查几何和像素占用，通过后一起写入地图点和对应观测。前端逐帧提交不等待后台候选计算。后台繁忙时可以跳过当前建点任务，该帧图像仍可供后续任务匹配。

## 复现步骤

使用 Release 构建的无界面程序，输入 EuRoC MH_01_easy 的校正双目图像，串行运行两组，避免两个进程争抢 CPU。使用同一个可执行文件和前 1,100 帧，`EUROC_MH01` 指向解压后的 `MH_01_easy/mav0`。

```bash
export EUROC_MH01=/path/to/MH_01_easy/mav0

build-headless/extras/tiger_vslam \
  --euroc-dir "$EUROC_MH01" --image-mode rectified --max-frames 1100 \
  --output results/cross-keyframe-default --no-gui --profile-frontend --pose-every 0

build-headless/extras/tiger_vslam \
  --euroc-dir "$EUROC_MH01" --image-mode rectified --max-frames 1100 \
  --output results/cross-keyframe-disabled --no-gui --profile-frontend --pose-every 0 \
  --no-cross-keyframe-landmarks
```

核对两组的 `run.json` 已完成 1,100 帧，且 `cross_keyframe_landmarks` 分别为 `true` 和 `false`。核对轨迹时间戳与输入一致。使用 `frontend_stages.csv` 的 `frontend_total_ms` 计算全部帧的中位数和 P95，使用 `frontend_waits.csv` 的 `commit_ms` 计算提交等待 P95。把 `landmark_creation.csv` 的 `lk_created` 和 `orb_created` 分别求和，即可得到实际入图点数。ORB 的 `orb_matches` 列记录历史帧到当前帧的初步匹配数。

## 实测结果

| EuRoC 方案 | 前端中位数 | 前端 P95 | 提交等待 P95 | 入图跨帧点数 |
| --- | ---: | ---: | ---: | ---: |
| 历史对照，同步 LK | 23.74 ms | 48.68 ms | 19.05 ms | 936 |
| 历史对照，同步 LK + ORB | 25.21 ms | 91.74 ms | 73.76 ms | 1,006 |
| 当前默认，异步 LK + ORB | 25.92 ms | 40.53 ms | 19.64 ms | 945 |
| 同一程序关闭跨帧建点 | 23.92 ms | 40.13 ms | 18.66 ms | 0 |

前两行来自本次开发中保存的历史回放，后两行可以用上面的命令重跑。异步计算移除了前端提交对候选计算的依赖。单次开启与关闭对照中，开启组的前端中位数高 2.00 ms，P95 高 0.40 ms。

945 个异步点中，902 个来自 LK，43 个来自 ORB，23 个位于弱双目候选附近。91 个来源关键帧最终由 LK 写满 8 点，其中 ORB 没有获得候选名额。ORB 共取得 975 个历史帧到当前帧的初步匹配，但还要通过第三帧匹配、三角化、重投影和写回检查。现有异步日志无法把淘汰数量逐项归因。

这里的点数衡量的是 LK 优先时两路的实际贡献。若要比较方法本身的建点能力，需要固定关键帧、位姿、未占用像素区域和预算，让 LK 和 ORB 独立计算，再比较各阶段通过率及耗时。本次实验未运行该独立对照。

另用 TUM VI corridor4 原始双目图像和立体前后向检查运行 240 帧，实际写入 371 个 LK 点和 26 个 ORB 点。

## 默认配置

常规双目建图默认启用异步跨帧建点，原始和校正图像都适用。可用 `--no-cross-keyframe-landmarks` 关闭。归档回放、已有长期地图定位和关键帧载荷回收模式默认关闭。CLI 的 `--baseline` 也会关闭它，显式传入 `--cross-keyframe-landmarks` 可以覆盖该预设。
