# M2 第一批：地图点质量与生命周期统计

用户在已说明M2路线后要求“开始M2”。本批实施M2-A统计基础，遵循2026-11-17局部建图设计M2以及原方案第4节；不启用点剔除、改建点门限或改tracking/BA集合。M2-B行为维护仍需独立设计与验证。本文件中的实现选择由主Agent提出，不把它们称为用户已经逐项指定。

## 目的、边界与选择

需要知道点从哪里来、由多少个不同关键帧支持、距离约束有多弱，为维护策略提供事实。先做统计可避免把输入几何、筛选和调度同时改动，尤其不应在刚解决读图停顿后给在线前端加历史全扫描。

采用所有者内LandmarkManager保留出生事实，结束时一次性生成最终关系/质量报告。在线只在正式建点时追加出生记录、导入时创建未知来源记录；不逐帧重算质量，不另建持久反向索引，不迁移线程。其他可选方案是每帧维护质量脏队列（新增预算/时效协议）或直接启用剔除（无法归因）；本批均不采用。

M1索引继续是正式关系模块，不改变其写入契约。最终支持统计对所有者提交中的最终frames进行一次只读聚合，不维护第二套长期关系；测试与M1索引独立核对。报告放在FinishOwnedMap的最终轨迹写出之后、run summary计时及finished hook之前，所以日志、计算和取消均处于整体耗时/完成状态内；不在writer内重入owner。

## 出生事实与所有权

新增LandmarkManager，记录数始终等于稳定point槽位数；不替代XYZ或修改点/观测。每条记录包含source（rectified_stereo_seed/raw_stereo_seed/archive_unknown）、birth_keyframe（导入为-1）、原始左相机seed位置及该次绑定的独立实际观测。保留绑定引用以使用原相机/噪声，只有一条出生测量，不复制图像或全部观测历史。

Process在正式观测提交之前准备新增记录并reserve；已验证的安装阶段不得分配或抛异常。拒绝、取消、坏种子不得新增出生记录。Import一次性准备unknown记录并随正式地图安装；不根据最早剩余观测猜测真正出生。BA/legacy不增删槽位，不改出生事实。读取副本需遵循owner线程及重入检查。最终writer之前获取一次按值metadata快照，避免writer重入和借用跨写；副本规模明确记录，仅离线使用。

## 支持、alias与建议状态

最终按frame ID升序遍历正式观测，统计每个raw点的不同观察帧数、不同KF数、first/last surviving KF；同帧重复测量只能计一次，普通帧不增加KF支持。用last-seen标记可去重，无需为每点保存历史集合。

调用方显式提供与生产snapshot相同的historical→async→global融合resolver。报告对其返回的ID映射求闭包，验证范围与环路；canonical组支持是成员观察帧/KF集合的并集，同帧去重。不以相同XYZ、零支持或最近坐标同步是否修改来猜alias。未知archive的历史alias不在文件中，source和alias历史缺失必须标明；只能报告当前session已知resolver关系。

建议状态仅供统计：alias（已知非代表槽位）、unobserved（无正式观察帧）、unsupported（有普通帧但无KF）、candidate（1个不同KF）、confirmed（至少2个不同KF）。这是支持证据标签，不是实际激活/退休状态。weak_depth独立于状态；远点仍可能对旋转跟踪有用。单次残差异常不把整点标无效。本批不推断found/visible、不定义候选寿命、不执行invalid/retired转换。

## 几何质量

复用绑定StereoFactorFactory的实际白化残差和点Jacobian：rectified只用独立(uL,vL,uR)三个分量；raw用(uL,vL,uR,vR)四个分量；单目仅两个分量不得伪造有限三维精度。像素协方差含左右各自的各向异性/相关性及现有patch平方根信息，不重复计权，不把衍生右v计为独立观测。

在左相机局部坐标用零位姿Evaluate，令J为白化点Jacobian，H=JᵀJ，C=H⁻¹。要求有限正定且最小特征值大于最大值的1e-12；失败输出明确reason和null，不输出NaN或零方差。该C只是固定位姿/固定标定下的单次双目局部线性协方差，不是联合BA边缘协方差，也不累加假定独立的所有历史观测。

rectified统计z与sigma_z；raw统计正range及sigma_range，不能用z>0拒绝合法后半球点。检查真实模型投影及两条实测射线上的正range，梯度分别为(0,0,1)和p/|p|，sigma=sqrt(gᵀCg)。同时记录独立DOF、白化残差平方、其噪声卡方阈值与视差角，均不作为新接纳门限。

区分不可变birth质量和final reference质量：前者使用存下的原seed位置/测量；后者用最终canonical点与其最早可用于双目质量计算的KF观测。按frame/ordinal顺序尝试，单条坏观测不阻止后续合法参考；reference_frame必须明确。Import birth质量为unknown，允许单独得到当前reference质量。没有有效参考则保留缺失原因，不制造0不确定性。

relative_sigma=sigma/distance；weak_depth标签阈值0.25仅用于报告分组，不影响有效性或建议状态。分布bins为[0,.05)、[.05,.1)、[.1,.25)、[.25,.5)、[.5,1)、[1,+∞)，不可估计单独计数；不把这个诊断阈值称作生产剔除策略。

## 输出、完成与规模

始终输出landmark_quality.json：schema_version、completed、mode=statistics_only、maintenance_enabled=false、session/标定/噪声版本、raw/canonical点数、来源/建议状态/质量reason计数、birth和final relative_sigma分布、扫描帧/观测及测量评估次数、实际内存副本规模、diagnostics_ms。profile时另写landmark_quality.csv，每raw槽位一行，包含provenance、birth KF、当前raw及canonical支持、代表ID、建议状态、两种质量与参考帧；缺失值空白，JSON用null，完整schema写入README。非profile不创建逐点CSV。

正常报告输出/flush错误传播，不提前标run completed；checkpoint按帧扫描及点质量计算每64个点调用，抛出原取消异常，writer按既有规则fence，run保持未完成。finished hook时报告已完整。新增统计成本单列且计入run整体秒数，不改变frontend_total范围；代码不启动线程、不改RNG、噪声、读图缓存或BA调度。

预计12–18个源码/测试/构建/文档文件、约900–1500行（含测试）。纯几何、出生管理、聚合报告/序列化拆分；功能cpp均≤500行。任务只修改相关文件。原始图像、Landmark/Archive XYZ格式及已有CLI开关不变；不保存无法从旧archive恢复的历史字段，不声称跨运行持久生命周期已实现。

## 验收

TDD：独立针孔视差传播oracle验证sigma_z、像素噪声×2使sigma×2、baseline×2降低不确定性、距离增加使不确定性增大、权重只用一次、实际KB后半球、混合模型、单目/退化/坏binding/反向射线/非有限值、相关噪声。支持去重与alias组并集/链/同XYZ非alias/非法resolver、普通帧不充当KF、unknown导入、候选/确认/弱深度互相独立。出生记录随正式点原子追加，取消/拒绝/错误不改变，BA/legacy后出生不变。

生产合成ProcessEuroc验证profile开/关、raw/rectified、归档重放、finished时artifact可读、点/帧/观测与M1索引一致、真实融合与取消错误路径。BA关闭时对保留旧二进制比较轨迹、archive、观测，避免把异步时序浮动当统计过滤。必须format→format-check→构建→相关测试→全量回归。MH_01及既有raw GUI完整序列复用运行入口，对照前端尾延迟、整体新增诊断耗时与online/final ATE；不以精度改善为该统计阶段完成标准。
