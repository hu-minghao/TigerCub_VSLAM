# SOFT启发的双目四视图一致性设计（待批准，尚未实施）

方案/数学与最终审核：主GPT-6.1 Sol。原模型分工为implementer GPT-6 Luna实施C++；该实施代理目前受外部配额限制，实施模型需用户决定，不能把本文当成已授权切换模型。独立设计审查由新的GPT-6.1 Sol审查Agent执行。本文是新增C++前的完整设计，不是结果报告。

## 目标与选择

在现有双目VSLAM前端增加独立右图时序测量，检验四视图关联一致性是否降低完整MH01/KITTI00固定1m平移RPE。保持两集统一参数、原标定/输入/评价协议和最终BA；GT仅评价，无轨迹平滑、尺度拟合、补帧或按结果选择片段。

原论文依据：[SOFT-SLAM p5 §4.1](/home/huminghao/paper/soft_slam.pdf#page=5)的 Lprev→Rprev→Rnow→Lnow→Lprev 环；研究见[迁移研究](../../programs/extras/soft_slam_transfer_research.md)。这里采用现有LK匹配器增加右时间边，是本项目派生适配，不能称完整复现SOFT或保证0.5%。另外两候选为左图essential-first旋转/米制平移解耦、SOFT2多候选透视匹配；它们改动更大且有退化/汽车假设，本阶段只选四图约束。已失败的分桶、NCC唯一峰、硬右图行光度refiner和anchor刷新不重做。

固定父为已保留R5：source snapshot7adc，ROOT binary1b4026e，--loop-closure --global-iterations100，features1200、ba_window10、ba_iterations8、pose_graph=false。R6已失败；R7的完整MH已严格退化，必要双集门禁已确定不能保留，KITTI仍正常完成后归档。预案local16尚未运行，暂缓，不与本因素混合。当前父MH1.5738915563399019%、KI4.110252606826508%，尚未达到0.5%。

## 数学与测量方向

已有独立路径为左时序Lprev↔Lnow及当前stereo Lnow↔Rnow；上一帧stereo也已有测量。新增右时序：

- pR_temporal = LK(Rprev,Rnow,pR_prev)，从上一帧实际右点出发，无当前stereo坐标初始化，不从3D投影生成自证一致的答案。
- 反向LK返回pR_back，要求 ||pR_back−pR_prev|| <0.6px。
- 当前stereo测量为pR_stereo=(observation.right,observation.right_y)，要求 ||pR_temporal−pR_stereo|| <0.5px。

0.6/0.5从现有左时序/左右FB门槛继承，是主设计选择，不是论文数值，也不由GT调参。右时序使用与现有左时序相同的21×21、level3、COUNT|EPS(40,.001)、图内10px边界。原左右垂直差0.8px、所有光度/深度/优化门槛不变。允许实际right_y不同于left_y，不做硬行约束，不修改像素坐标或后端(uL,vL,uR)残差。

环可能共同闭错；这个条件只证明两条独立到Rnow的路径相容，不证明场景静态或对应必然正确。镜头/曝光、遮挡、弱纹理和右图运动模糊可能造成额外误拒，需通过完整轨迹和实际RPE检验。

## 评估范围与数据规则

仅对当前有有效stereo、且上一帧同一point ID唯一并有有效stereo的观测定义四视图检查。旧右点采用上帧真实(right,right_y)，不以左y代替。现有right_y注释应明确扩展为“显示及可选前端时序检查，不是后端纵坐标残差”。

无旧stereo、新点、恢复出的非相邻历史ID或旧ID不唯一时，缺少四视图信息，保留原分支并单独统计未评估，不伪称闭合通过。合法单目观测right=-1也保留。可评估的右时序跟踪失败、反向失败/越界、闭合超限则删除整个对应观测，顺序及幸存者point/pixel/right/right_y/weight全部保持；不降权、不改成假stereo、不额外补点、不使用最后位姿填充失败帧。

坐标和图像须有限、类型为灰度CV_8UC1且前后尺寸相同；合法“无测量”负哨兵与非有限/畸形输入分开，非有限当前2D坐标或格式错误明确拒绝调用，不能绕过门控传给优化器。失败前不部分改写输入vector。无可评估点时不调用空LK。

## 模块与生命周期

新增独立StereoTemporalCycle（stereo_temporal_cycle.h/.cpp），每一图像对只构造一次：从previous.right/current.right和上帧观测计算、缓存右时序/反向结果，按稳定point ID索引。只对forward成功且有限、在图内的点运行reverse，避免把失败坐标送入OpenCV。旧重复ID标记不可评估，不随意选一个起点。

Filter(std::vector<Observation>&)只消费缓存并筛选当前观测；返回/累积明确统计。stats()只读。缓存仅活到当前帧结束，不保存跨帧图像/地图引用，避免图校正/融合后陈旧ID或pose。新建点无旧记录，自然不评估。原始images与landmarks一律不修改。

pipeline在每个“MatchStereo后、optimizer.Track前”入口调用同一缓存Filter：正常跟踪、Recover后stereo复验、anchor重新对齐后的stereo复验。anchor若失败恢复原frame，恢复的是已通过首轮cycle检查的副本；不能恢复被首轮删除的候选。恢复匹配若重新引入旧ID也须复验；没有相邻旧ID则保留原恢复机制。第一帧完全不构造cycle。成功帧尾将该帧统计合并一次，之后销毁缓存。

native run.json新增temporal_cycle对象：enabled、right_tracks_attempted、right_tracks_valid、unassessable_checks、measurement_checks、rejection_events。后3项是Filter调用事件数，不是唯一点数；同帧多次检查明确可重复。统计不能影响筛选结果，关模式全部为0。GUI继续显示现有实际存活特征/轨迹，不加新文字或曲线，不把1s曲线改作1m验收。

## 开关、默认和边界

StereoConfig::stereo_temporal_cycle=false；CLI --stereo-cycle只打开本因素；--baseline按现有参数顺序清除此开关。默认关闭时不构造对象、不调用新LK、不改旧Track/MatchStereo/Anchor/Bundle数学。直接API与CLI均在读数据/写输出前拒绝cycle+refine-map，避免旧缓存未经新测量检查却冒称已应用；旧archive格式及图选项不改变。

## 修改范围

预计9文件，约350–550行含测试：新h/cpp与tests/keyframe_temporal_cycle_test.cpp；euroc.h配置/注释，euroc_cli.cpp开关/合法组合，euroc_pipeline.cpp缓存调用与native统计；根CMakeLists、cmake/Extras.cmake、tests/CMakeLists注册新模块/格式文件/CTest。每个新功能cpp<500行，核心预计<200行，C++17/Google风格，不新增依赖。先在独立工作树实现，ROOT已交付代码保持不动；失败整个新因素精确回退，保留patch/binary/完整结果。

## 验证和验收

先测试后实现：独立四图已知亚像素平移/视差、注入错误右路径、右图遮挡/FB失败、边界、空输入、单目/新点/重复ID、无坐标/ID/权重副作用、anchor二次Filter/恢复重引入、defaultoff/CLI与直接API组合。关闭Filter的真实接线mutant必须使相关测试失败，恢复后通过；合成纹理不从待测优化器生成真值，不因失败放宽门槛或删样本。

format→format-check→完整build→相关测试及全部回归（真实cmake -E chdir build ctest，不用本机无效--test-dir）。基于新二进制defaultoff做新control，再只加--stereo-cycle做candidate，两集均完整跑，同20保护文件/所有固定3555与4540片段/实际CSV-TUM/有限单位四元数/原生完成及退出；不把旧binary浮点变化当作新收益。保存当前1b父结果与新control，不挑较好基线。

候选对新同binary control及已保留R5均须两集final nonworse(relative epsilon1e-6)，至少一实质改善；小收益仍按预定一次固定复现，不挑最好。额外事件统计必须证明检查有实际覆盖，不能以0评估当作算法有效。若缺支持导致原生失跟/失败则拒绝，不加静默放行以保轨迹。两阶段分别报告，时间不限、最多2个大native并发。新V101始终保留至最终冻结后一次独立验证，不用它选门槛/方案。

任何论文结果不替代本项目固定1m目标。当前尚无本方案代码或benchmark收益，用户批准完整描述和实施模型后，再用writing-plans编写逐任务实施计划。
