# 在线回环与姿态图使用说明

> 历史实验记录。以下命令适用于当时的同步回环实现。当前建图入口见 [异步双目回环](async_stereo_loop.md)。

图模块方案/审核：GPT-6.1 Sol，C++实施：GPT-6 Luna；SOFT四图模块经用户批准由GPT-6.1 Sol实施，并由独立Sol复审。当前源码已同步项目根目录，格式化、格式检查、编译及本地完整112项回归通过。双集真实姿态图对照已完成：MH01平移RPE退化，新图默认关闭，保留为可选功能。

## 运行

```bash
/home/huminghao/vslam/learn_vslam/build/extras/vslam_keyframe_localization \
  --euroc-dir /home/huminghao/data/euroc/MH_01_easy/mav0 \
  --output /tmp/mh01_pose_graph_gui --pose-graph --gui
```

KITTI使用已准备的只读输入适配器：

```bash
/home/huminghao/vslam/learn_vslam/build/extras/vslam_keyframe_localization \
  --euroc-dir /tmp/vslam_kitti00_adapter/input/mav0 \
  --output /tmp/kitti00_pose_graph_gui --pose-graph --gui
```

界面初始暂停，点击底部“运行”；可暂停、单步、重新开始。优化阶段也通过checkpoint响应暂停和取消。KITTI适配器仅含双目，不加 `--imu`。加 `--no-gui` 可用相同算法离线运行。

`--pose-graph`自动启用历史回环；`--loop-closure`单独运行既有历史关联/地图融合及联合BA，不运行新姿态图。两者默认关闭；`--baseline`关闭它们，参数按输入顺序生效。新图不兼容`--refine-map`。目前已保留的最佳配置是`--loop-closure --global-iterations 100 --stereo-cycle`（姿态图关闭）；新图完整MH01为1.581825%，对照1.573892%，不能作为精度提升配置。

## 可视化指标与评价口径

现有GUI显示特征年龄颜色、短尾迹、上下排列的特征追踪和左右匹配、三维轨迹、姿态、跟踪数量、近1秒运动、CPU/内存与计算耗时。最终精化后可切换前后轨迹。

GUI误差曲线按既有**1秒**RPE计算，与本批验收的固定**1米**RPE不是同一指标。正式是否小于0.5%只看被冻结的`evaluate_euroc_distance.py`全序列评分及全部固定片段。不能拿GUI曲线当1m验收结果。

MH01的GT只被GUI RuntimeEvaluator和独立评价脚本读取，估计pipeline不持有评价器。KITTI输入适配器没有GT，因此XYZ/RPY、追踪/地图/耗时/资源等正常显示，ATE与真值RPE显示N/A；离线评分使用独立evaluation适配器。

## 模块范围和输出

回环候选仍是估计位姿附近、时间间隔足够的历史关键帧，经双视角LK/图像块/双目/PnP验证。当前没有独立全局BoW外观检索，不能保证大漂移后找回历史位置。新模块为固定尺度SE3关键帧图；相邻边在建图时保存，回环边使用验证得到的相对位姿。优化后同步普通帧、路标、融合别名和重定位缓存。

`pose_graph.csv`逐次记录节点数、里程计/回环边数、求解状态、初末cost和耗时，10列；`run.json`中的pose_graph字段记录enabled/edges/optimizations/failures。完成处理与求解cost下降都不代表真值精度提高，必须比较同binary的开/关图对照。

静态审核确认pose_graph阶段已接GUI，但当前阶段迭代文字固定0/50，没有逐迭代刷新；这不影响求解迭代或暂停checkpoint。真实MH01的Qt离屏400帧交互测试已通过：阶段暂停、单步、取消重启及最终轨迹图层切换；这不等于实际桌面窗口测试。


## KITTI 界面同时显示参考曲线

现有 `evaluation/mav0` 的cam0/cam1实际链接到上面同一input相机目录，另有官方GT转换文件。因此仅用于界面查看时，可以运行下列组合视图，让RuntimeEvaluator找到参考；估计器仍只读取同样的相机图像与标定：

```bash
/home/huminghao/vslam/learn_vslam/build/extras/vslam_keyframe_localization \
  --euroc-dir /tmp/vslam_kitti00_adapter/evaluation/mav0 \
  --output /tmp/kitti00_pose_graph_gui_with_reference --pose-graph --gui
```

GT由GUI独立评价器读取，不提供给匹配、建图、回环或图优化。正式基准仍固定使用无GT的`input/mav0`作为算法输入，并以`evaluation/mav0`独立离线评分；不改变已固定的实验命令。该组合视图命令经过目录/源路径审核；界面RPE仍是1秒口径。


## 已完成验证

- 本地配置/格式化/格式检查/完整编译：通过；当前SOFT源码完整CTest 112/112通过，664.60秒（旧图版本110项证据另存）。
- 隔离工作树完整MH01：107次图优化均usable、failure0，3682帧；最终1m平移RPE1.581825%，关闭姿态图的对照1.573892%，拒绝作为准确度改进。
- 完整KITTI00：4541帧，0个验证回环、0次图优化；最终微小差异不归因为姿态图收益。当前检索并非全局外观BoW。
- 离屏GUI真实MH01 400帧：退出0、3次图优化、CSV十列、cost非增、暂停/单步/取消重启和前后轨迹切换验证通过。

主Agent GPT-6.1 Sol方案与关键审核，implementer GPT-6 Luna实现C++。图模块实验子Agent外部配额中断后，主Agent接管该模块已编译代码的调度、评价及本地集成。后续SOFT第8轮由用户明确批准GPT-6.1 Sol接手新C++，且其四图一致性源码已通过隔离完整112回归与双集精度守卫、安全同步本地；新本地构建和112项完整回归通过（664.60秒）。详细证据：[实验进度](../../../autoresearch/loop-261019-0834-orb2-near/progress.md)、[图对照审计](../../../autoresearch/loop-261019-0834-orb2-near/round-03/parent_audit.json)。

本批10因素已结束，目标MH01与KITTI00的1m平移RPE<0.5%尚未达到。独立V1_01原基线和保留方案均在零基frame1763失跟，无完整RPE，独立泛化验证未通过。


## 当前已保留配置（SOFT第8轮；本地112回归通过）

MH01：

```bash
./build/extras/vslam_keyframe_localization \
  --euroc-dir /home/huminghao/data/euroc/MH_01_easy/mav0 \
  --loop-closure --global-iterations 100 --stereo-cycle --gui --output /tmp/mh01_best_gui
```

KITTI00（仅轨迹／运行指标）：

```bash
./build/extras/vslam_keyframe_localization \
  --euroc-dir /tmp/vslam_kitti00_adapter/input/mav0 \
  --loop-closure --global-iterations 100 --stereo-cycle --gui --output /tmp/kitti00_best_gui
```

features1200、BA窗10、局部8次保持默认；全局100次由命令明确设置，源码默认仍为30。参数按输入顺序生效，不追加会重置配置的`--baseline`。界面开始仍需点击运行。KITTI参考曲线查看可按上文使用同图像的evaluation适配器，正式基准继续用无GT input。

| 完整固定1m平移RPE RMSE | 全局精化前progress | 最终trajectory |
|---|---:|---:|
| MH01 | 1.615280% | 1.541257% |
| KITTI00 | 4.237991% | 4.099168% |

这是完整精化流程前后比较，包含关键帧全局BA、普通帧重定位和全帧联合BA，不能把全部变化归给其中一次求解。上表为本地新binary bd1的冻结完整复验，MH3682帧3555段、KITTI4541帧4540段及身份/全部端点/TUM审计通过，见autoresearch/loop-261019-0834-orb2-near/final-verification/parent_audit.json；源码254项与隔离8027ebc相同，ROOT完整112回归通过。隔离R8规范KITTI结果4.099215%单独保留，微小跨构建差异不算新算法收益。SOFT独立跟踪前帧右图→当前右图，与当前双目匹配做一致性检查，默认关闭，通过`--stereo-cycle`启用；不新增后端约束。MH最终改善，但在线progress相较OFF的1.608118%略退化。未达到0.5%目标；加点与增大窗口均因另一序列退化而拒绝，不拼接配置。R9增加局部预算和R10 dense局部联合路径均在完整双集final退化，已舍弃；10因素搜索结束，本节命令采用保留R8。冻结后的本地双集完整复验已结束；独立V101原基线和best各唯一一次都在frame1763失跟，不能比较完整精度，不重试、补帧或按前缀评分。完整报告见autoresearch/loop-261019-0834-orb2-near/results.md。
