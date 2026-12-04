# 全局双目回环与运行时显示

> 历史实验记录。以下命令适用于当时的同步回环实现。当前建图入口见 [异步双目回环](async_stereo_loop.md)。

新模式默认关闭。使用固定 ORB/FBoW 词典做外观检索，连续候选一致性后，独立双目几何估计相对 SE(3)。通过验证后准备姿态图、全帧轨迹、地图融合及重定位缓存，并原子提交。真值不进入估计器；图优化代价下降不等同真实精度提升。

实施和完整验证结果：`experiments/global-loop-261021/task7/results.md`。本轮未达到 1m 位移 RPE <0.5% 或旋转误差 <0.001deg/m，不替换原推荐方案。

2026-10-22 已完成 MH01 全序列比较（3682 帧，3555 个固定 1m 段）：

| 策略 | 最终位移 RPE % | 最终旋转 RPE deg/m | 最终 ATE m |
|---|---:|---:|---:|
| 原控制方案 | 1.541257 | 0.147313 | 0.013703 |
| 新全局回环 | 1.602421 | 0.146229 | 0.016105 |

新模式成功提交 8 条回环；当前相机平移纠正平均 2.410cm、最大 7.030cm，旋转纠正平均 0.2037°、最大 0.4773°。最终 BA 相对该模式自身在线轨迹改善了三项指标，但最终位移 RPE 和 ATE 仍差于控制方案。控制方案使用旧回环关联，新模式替换该路径，不能将全部差异单独归因于姿态图优化。

KITTI00 全部 4541 帧、4540 个固定 1m 段已完成评价：提交 31 条回环，当前相机平移纠正平均 55.569cm、最大 583.681cm，旋转纠正平均 0.2470°、最大 1.7323°；历史轨迹任一帧最大单次平移纠正为 602.096cm。修正幅度不是误差改善量。

| KITTI00 策略 | 最终位移 RPE % | 最终旋转 RPE deg/m | 最终 ATE m |
|---|---:|---:|---:|
| 原控制方案 | 4.099225 | 0.180201 | 3.954976 |
| 新全局回环 | 4.101682 | 0.179711 | 1.206265 |

新模式最终 BA 将自身位移 RPE 从 4.265109% 降至 4.101682%，但仍略差于原控制；ATE 明显降低。仅检测模式的严格字节一致性守卫在两个主数据集上均未通过，离散跟踪字段相同不能替代该守卫。独立 V201 的 control/global 均报 `Too few stereo landmarks` 并在初始化阶段退出，独立验证未通过；没有完整轨迹，不提供伪造精度。

## 桌面运行

在项目根目录构建完成后，MH01：

```bash
./build/extras/vslam_keyframe_localization \
  --euroc-dir /home/huminghao/data/euroc/MH_01_easy/mav0 \
  --global-loop-closure \
  --loop-vocabulary /home/huminghao/vslam/catkin_monovo_ws/src/vo/vocab/orb_vocab.fbow \
  --global-iterations 100 --stereo-cycle --gui \
  --output /tmp/mh01_global_loop_gui
```

KITTI00 的图像来自 `/home/huminghao/data/00`。2026-10-23 已按原适配逻辑恢复到项目内的 `runtime_data/kitti00_adapter`，4541 对图像均可读取，9 个索引/标定/真值文件的哈希与原实验一致，校验记录为该目录下 `restoration_check.json`。`input/mav0` 没有真值；下方 GUI 命令使用 `evaluation/mav0`，允许界面读取官方真值显示参考轨迹和指标，真值不进入估计器。

```bash
./build/extras/vslam_keyframe_localization \
  --euroc-dir runtime_data/kitti00_adapter/evaluation/mav0 \
  --global-loop-closure \
  --loop-vocabulary /home/huminghao/vslam/catkin_monovo_ws/src/vo/vocab/orb_vocab.fbow \
  --global-iterations 100 --stereo-cycle --gui \
  --output /tmp/kitti00_global_loop_gui
```

初始暂停；底部运行、暂停、单步、重新开始控制处理。图求解也经过暂停/取消检查点。勾选“回环边”显示已提交回环；端点从当前选择的精化前/后轨迹按帧 ID 解析。最右侧显示回环数、内点、纠正量和状态。改用 `input/mav0` 时，真值精度指标显示 N/A。界面 RPE 是既有 1s 口径，KITTI 找不到满足时间容差的配对时该指标为 N/A；不能当作本轮离线固定 1m RPE。原临时适配器和隔离构建仍不可用，新适配目录不改变已归档实验结果。

## 模式

- `--global-loop-closure --loop-vocabulary FILE`：全局检测与提交，不能同时使用旧 `--loop-closure`/`--pose-graph` 或 `--refine-map`。
- `--loop-detect-only --loop-vocabulary FILE`：仅诊断；可以加入旧最佳控制命令，新增分支不提交地图或图纠正。
- 不加新开关：保留旧路径，不加载词典或提取额外 ORB。缺少 FBoW 的构建仍支持旧功能，新模式在读数据前明确报错。
- 参数按输入顺序生效；`--baseline` 会重置新开关。离线运行将 `--gui` 换成 `--no-gui`。

## 回环次数与修正量

`global_loop_events.csv` 区分 query、rejected、verified 和 committed。只有 `accepted=true, stage=committed` 是成功提交回环；几何通过、残留文件目录均不能算成功闭环。

每条事件保存参考/当前帧、匹配和内点数、当前相机中心位移 `correction_m`、SO(3) 纠正角 `correction_rad`（报告转换成度）、求解代价与实际迭代数。平移量是相机中心在纠正前后的距离，不是世界到相机变换的 translation 字段差。

已提交回环的 `loops/<current>/` 保存同一时间前缀的 `before_graph`/`after_graph` CSV、TUM 和 `matches.csv`。匹配证据包含左右观测和四视图二维残差范数。取消或写入失败可能留下未提交暂存目录；需以事件对账。

分析报告按数据集、模式列出已记录验证尝试、几何通过、成功提交次数；`loop-corrections.csv` 逐条列出内点、当前帧平移/旋转纠正量、历史轨迹平均/最大纠正量，以及同前缀 ATE 和固定 1m RPE。历史纠正量不做额外对齐。

`progress.csv` 是所有在线纠正结束、最终精化之前的完整轨迹；`trajectory.csv` 是最终精化结果。它们可以比较最终 BA 的净变化。每次图纠正的前后文件仅与同一前缀比较；完整无新回环的控制轨迹来自单独控制运行，不能把 progress 当成无回环轨迹。

`run.json` 的 `global_loop_closures_accepted` 与 committed 唯一事件对账。通用融合计数标有 `fusion_totals_scope=legacy_only`，不得当成全局模式的融合总数。
