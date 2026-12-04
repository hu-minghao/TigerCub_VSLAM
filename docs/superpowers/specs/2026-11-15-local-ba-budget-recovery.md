# 局部 BA 历史预算恢复

用户已授权验证新策略并排查精度退化。第一轮只回收实际未用活动扫描额度。

## 契约
活动扫描仍至多总预算的3/4（存在历史候选时）；历史扫描上限改为总预算减实际活动扫描。总构建扫描不得超过max_observations；候选评分额度仍独立24000。legacy默认与算法不变。不得同时改变候选/排序、自由活动共享点过滤、固定边界、求解器、全局迭代或噪声。历史无效时不再回填活动。

新增回归案例必须在旧实现失败，验证活动80、历史先40无关后40共享、总预算160时能保留后40共享历史观测；活动点和观测顺序保持既有规则。更新受预算语义影响的精确断言，不弱化总额限制。

验收辅助工具复制到recovery目录，保留B3旧证据。允许历史扫描超过原1/4，但必须小于等于总额减实际活动扫描。正负夹具覆盖。

## 实验
保持MH_01原1200特征、gap5、window10、local8、global30、threads4/2/4、defer=false；先temporal再covisibility。比较online、pre_global、post_global、final的ATE和1秒RPE；不关闭全局优化或放宽阈值。原始鱼眼1927帧GUI回归，无GT不得报告ATE通过。先机制和定向测试再真实数据；最终代码执行完整回归。

预期修改约5文件、100行内：选择器、现有选择器测试、README、新验证器及测试。先format、format-check、编译、相关测试。已有B3未提交内容保留，不提交、不推送。若第一轮精度仍差，用证据单独调查下一因素，最多10轮、连续3轮无进展停止。残差增加不视为精度成功。

## 第2轮：统一后端的外点剔除后重估（诊断后追加）
固定round1在线地图，global30重放复现final11.635cm；global100达到CONVERGENCE但final7.985cm；其剪枝地图再global30→3.041cm。保持每轮30，直接round1的visual_map二次global30：temporal2.676cm/covisibility3.008cm。visual_map含普通帧重估，但全局BA只读关键帧观测及点，故第二轮全局输入等价于第一次剪枝后直接再优化；产品仍须实际两轮验证。

新增StereoConfig.global_ba_passes，追加字段默认1；CLI --global-ba-passes N，只允许1或2；passes2且global_adjustment=false提前拒绝（不创建输出）。统一于两种相机和任意局部模式，不绑定neighborhood，不改变local selection、噪声、每轮迭代数、solver类型。全局阶段按配置次数调用现有optimizer.Bundle（该函数剪枝每轮外点）；所有轮完成后才capture post_global、photometric、普通帧重估等既有阶段。默认passes1保持旧路径及hooks语义。启用2轮时全局进度上限为global_iterations*passes，跨轮单调；求解失败/取消照旧传播，不导出completed true。

run.json记录global_ba_passes配置。README说明可选两阶段、默认1及收益范围；完整MH_01最终误差需真实二轮生产路径确认，不能只引用scratch重放。新增/扩展测试验证默认/非法配置、CLIhelp和summary，两个相机均支持；受控外点场景通过独立顺序一轮归档重放对照真正两轮生产路径，确保每轮重新构建剪枝后观测、普通帧重估及stage快照在两轮之后。只用一轮将不满足测试。不得仅测配置回声。

约8文件/150行范围；必要时拆新测试并注册CMake，功能.cpp不得超过500行。先RED实际缺少两轮行为，再最小实现，format→format-check→完整build→相关测试。保留预算修复和所有原证据，仍不提交。先前“legacy不变”指局部legacy选择及默认单轮运行不变；显式2轮是统一全局backend的独立开关。
