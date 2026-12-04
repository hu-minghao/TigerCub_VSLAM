# 稳定性缺陷修复

用户要求对上一阶段的MH最终精化和raw建点不足进行排查，达到足够稳定性。只修复已证实的失败链，不推进M2-B，不以重试/降低几何门限伪装稳定。

## 已证实的raw缺陷与修复边界

现场frame1200在关键帧Process中因旧观测+合法seeds<30而终止；两个成功样本同帧恰好30。真实生产链的非共面raw model-pixel夹具29观测、0seeds能通过StereoOptimizer和DescribeTracking（有效位姿、极小残差、4网格覆盖），但CommitTrackedFrame必抛同一异常，0.037秒、5次确定性RED。30观测提交成功，初始化29失败保持空地图。该夹具锁定现场故障模式，未证明现场鱼眼支持数变化的具体原因。

保留Process现有全部源版本、种子、模型几何验证与30观测门限。在原Too few位置抛专用InsufficientKeyframeSupport（继承runtime_error，异常中附tracked/seeds计数，仍以Too few stereo landmarks开头）。Process现有事务取消保证正式状态无部分写入。

CommitTrackedFrame只在调用Process的狭窄范围捕获此专用异常。只有已存在正式关键帧、tracked.pose_valid、非初始化且旧观测至少15时，使用原tracked.frame/source调用CommitOrdinary。原始观测、位姿、anchor相对关系由既有普通帧路径安装；不晋升seeds，不追加出生记录，不调用人为重复跟踪，不将帧伪标为关键帧，不吞其他异常。事件保留proposal cancelled及支持不足原因，下一帧正常重新评估需求。该方案由主Agent提出，用于执行用户已授权的稳定性修复。

初始化不足30、跟踪失效、坏seed/绑定、stale token、取消/IO/分配等继续失败。关键帧支持至少30的成功路径不变，普通帧合法跟踪至少15的要求不变。

## MH已确定的PnP自洽缺陷

固定失败online_map在global BA前Track3333通过；重做生产Bundle30×2后精确重现失败，关键帧中心与原失败postglobal最大差0.33微米。最小归档43,616B含两帧899点，0.057秒重复3次真实RED：RANSAC声称600、精化9。独立重投影显示其返回位姿在600中只有3个正深度/有限/左目误差≤1.5px；错误在Ceres之前。Global BA后8个弱约束点由15–22米到了9.8–80公里，但删单个最远点仅改变采样敏感性，不能作为生产剔除依据。

在原始600共识集上plain solvePnP ITERATIVE（useExtrinsicGuess=false）得到587个同1.5px实际支持；继续原有两阶段精化得到656观测，末次独立重算644支持。原anchor+全899盲优化仅51支持，不采用。该诊断区分了初值不自洽与Ceres本身制造坏步。

修复限定在rectified StereoOptimizer::Track（raw路径先返回不变）：RANSAC仍200次、1.5px、0.999和EPNP。接受报告内点>=15后，独立验证返回pose在该共识集中有限、点深度正、左目误差≤原1.5px的实际支持>=原15最低数。只有此检查失败，才进入有界恢复：优先检验输入原pose在同一共识集有至少15个factory.Inlier(...,2.5)真实支持，且是有限刚体（复用既有旋转1e-6准则）；通过才用它作精化初值。若原pose无效/不足，则在原共识集上一次无初值ITERATIVE重估，并以相同有限/正深度/1.5px≥15检查验证；仍失败返回false。不能盲用原pose或真值。

原因：仅ITERATIVE恢复在10种观测排序压力中9/10成功，shift449仍为0实际支持；已验证的原pose+同共识集方案10/10成功（8次触发恢复，原pose真实共识支持502–572），最终实际支持628–653。把完整899不加筛选直接用原pose优化只有51支持，不采用。原pose只用程序已有跟踪先验，不从anchor/真值专门拼额外先验；最终仍使用原899做相同重分类。重估成功后走完全相同的Huber两阶段优化、原始全部观测Inlier2.5筛选及最终15内点/有限位姿检查。不得假造inliers、使用truth、删远点、更改噪声/误差门限、放大BA预算或引入未限定重试。正常RANSAC返回位姿有至少15实际支持时路径不变。

最小实现放stereo_optimizer.cpp内部helper（≤500行），如组织需要可拆独立PnP helper，实施前报告root；回归测试tests/keyframe_pnp_consistency_test.cpp使用归档fixture及实际factory绑定。测试真实RED→GREEN、10种排列、位姿有限及至少600独立factory.Inlier真实支持（区别保留观测数）、无效原pose时的ITERATIVE备选、正常场景不退化、少于15及不可用对应仍失败。测试须使用保存的完整17位相机参数及独立752×480 rectified context/默认噪声，不依赖用户数据路径。样本文件可以放tests/data或使用稳定实验fixture路径，CMake显式传入路径；版本化保留小归档及SHA。不新增产品CLI/可调参数。

## 验收

先RED→GREEN锁定raw真实提交链的29恢复、30晋升、初始化29仍失败、无效跟踪/坏seed/stale/取消仍传播；核对帧连续、source版本、M1索引、origin记录及后续关键帧能继续。增加真实KB鱼眼同模式覆盖。format→format-check→build→相关测试，独立审查。

用户已明确采用推荐标准：最终MH_01及raw GUI各连续5次完整零中断，MH在线与最终ATE≤3cm，不靠放宽失败门限达标。另执行可控BA时序干扰回归，记录全部运行，不删失败，不据5次成功声称数学可靠性保证。该标准起初为主Agent暂定，现已由用户确认。每轮单因素最多10轮，连续3轮没有诊断进展则重审方案。完整回归必须通过。
