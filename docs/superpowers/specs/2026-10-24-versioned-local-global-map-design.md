# 前端局部估计与后端全局地图分离：设计草案

状态：需求问答已确认；独立 builder 检查的两项协议问题已修订并复核通过，用户已确认完整工程方案，按阶段A实施计划开始隔离实施。

规划与数学/架构审核：主 Agent GPT-6.1 Sol。确认后 C++、编译、局部调试、测试与实验：implementer GPT-6 Luna。

## 目标和已确认的边界

1. 前端独立连续估计，保留影响精度的重要步骤，包括当前双目追踪、pose refinement、anchor refinement、关键帧建图及局部 BA。局部 BA/建图不整体搬走。
2. 后端独占回环/PGO和全局地图修正准备；全图遍历、融合整理、历史轨迹物化与全量输出不占前端帧边界。
3. 同时输出连续局部里程计与带闭环修正的全局位姿；全局结果允许真实跳变。
4. 后台结果完成后直接重基前端当前部分，不因新增帧/点或正常局部 BA 更新而重算全局优化；前端不等待后台。
5. 先保持当前前端 BA 模型/约束，改同步和数据访问；再独立评估增量局部求解。每轮只改变一个主要因素。
6. 仅 MH_01 开发，关键帧任务不丢，GT仅评价。保留原六项严格精度不退化标准；新增前端首次在线连续位姿的固定1米RPE验收，记录不被后处理回写。
7. 实时目标：同一端到端前端计时口径 mean/p95均≤50ms，包含关键帧帧、局部BA、入队、重基准备/提交/清理、正常输出与启用时的可视化工作；不以搬走工作或平均FPS替代。另报max、超50ms比例、后台吞吐、反馈延迟、CPU/RSS、排空/最终优化。
8. 没有后台总耗时110%上限。精度目标仍为1m位移RPE<0.5%、旋转<0.001deg/m，不能承诺架构调整自然达到。

## 事实与主要成本

上一轮7次修正总计2.8693s，仅占前端累计542.9774s的约0.53%；消除修正停顿主要改善max与响应性，不能单靠它令mean/p95达到50ms。必须先分项profile，量化LK/双目/pose/anchor/BA检索与求解/别名/cache/输出等占比，再选择前端效率因素。

当前已实现的async loop独立检测/PGO，但前端修正仍copy全部frames/points/fusion，推断point host并扫描全部观测，融合/别名全量整理、重定位cache刷新、前后全轨迹I/O、ACK snapshot复制与旧对象析构。实测修正总耗时max649.28ms，而swap仅max0.018733ms。

当前Bundle是最近10KF可变窗口，但还扫描全部历史KF，加入窗口所选points在历史KF中的固定观测因子。固定条件i<=begin（包括窗口首KF）以及所有相关历史因子必须保留。不可把“只留10帧”误当等价优化。

现有Landmark无持久host/版本，point/frame ID为append vector索引。host按当时canonical观测中最早有效KF推断。fusion以min(point ID)为代表，保留原keep点坐标，每帧canonicalize按原观测顺序去重。这些语义影响精度和必须验证的等价性。

原效率批三项已失败：reverse BF pruning、reciprocal LK、Jet9→Jet6，不重复作为本批新假设。

## 选择的架构

采用“前端局部估计 + 锚点表示/局部覆盖层 + 后端版本化全局修正场”，渐进建立MapReadView接口。保持C++17/Ceres/OpenCV，不在第一阶段引入新求解器依赖。

不选择单个map→odom SE3修正整张图：PGO对每KF的修正不同，不能用一个刚体代替非刚性地图变化。局部/全局输出之间的连续性桥仅用于输出坐标约定，不替代地图修正场。

不一次性引入通用数据库式persistent map系统。先建立稳定ID、索引与后端准备的不可变锚点/别名版本，按实际访问建立分块只读历史存储和局部可变覆盖，避免为了形式上的不可变重写所有算法。

```mermaid
flowchart LR
  F[前端追踪与局部BA] -->|有序局部更新| A[后端归档与发布协调]
  A -->|冻结快照| O[回环检测与全局求解]
  O -->|锚点修正和融合计划| A
  A -->|不可变版本与修正场| R[前端局部重基]
  R -->|ACK与接受的融合操作| A
  R -->|一致版本| F
  A --> H[全局地图与历史轨迹物化]
```

### 所有权与数据流

- FrontendLocalState：只由前端线程写。保留当前/上一帧、当前局部BA的可变状态、相关host点/普通帧依赖、追踪cache和未归档的局部修改。后端不可持有它的可变引用。
- GlobalMapArchive：后端拥有完整历史数据。前端以有序journal发送新增帧/点、局部BA改动和观测增删；历史条目采用稳定ID，跨线程只传值或已冻结数据块。
- ObservationIndex：维护point→有序观测、host→点、anchor→普通帧等关系。局部BA按索引找原来同一批固定/可变因子，保持历史KF/观测顺序。融合冲突检查按受影响point查索引，不扫描全部地图。索引允许随历史增长，目标是消除热路径全量遍历，不宣称前端全部元数据内存恒定。
- PublishedMapRevision：后端准备的只读全局锚点姿态/修正场、规范ID/别名视图、归档水位与session/global epoch；前端和viewer通过同一版本句柄读取，不同时访问未冻结的后端容器。
- 前端工作集是依赖闭包，不仅10KF：包括选中点的全部历史固定边界因子、活跃host的依赖点/普通帧、当前追踪和重定位所需状态。固定历史因子按只读视图读取，无需copy整张历史地图。
- 后端内部增加一个轻量归档/发布协调职责，和耗时的检测/求解任务分开调度，使journal摄入与版本准备不会因为长求解停止。具体是独立协调线程还是现有后台worker加独立求解线程，由实施计划根据队列依赖确定，必须保持单一全局地图写者。

### 版本含义

区分session generation、global epoch、frontend event sequence及局部对象revision。普通新帧/点不会增加global epoch，也不会令有效PGO结果作废。只有一次成功全局修正提交才推进global epoch。旧会话/重复ACK/非有限或非法SE3仍拒绝；“直接重基”不绕过校验。

全局优化结果在顺序优化队列中提交，最多一个待确认的全局修正；后端等待ACK不阻塞前端。基准global epoch在提交链中保持确定次序，不同时发布两个互不知晓的基版本结果。前端正常推进只体现为frontend seq增加，走确定的重基规则。

### 精确快照与水位协议（builder-check补充）

每个结果携带session、proposal ID、base global epoch e、solve_snapshot_seq s，以及不可变求解快照ID。B_i/C_i和图节点集合永久绑定该快照，不因求解期间新journal到达而修改。几何匹配也绑定其源KF数据版本。

归档协调器可在求解期间继续摄入journal。准备可发布地图/融合计划时冻结另一个不可变视图，明确prepared_archive_seq m（m≥s）及fusion_plan_seq=m。用同一求解产生的逐锚点右修正B_i⁻¹C_i作用于m视图的当前地图状态；融合计划以m视图的观测/host/别名为准。不得以m时刻的pose冒充求解的B_i，也不得把m的融合数据标作来自s。

前端在帧边界提交时取自己的完整当前状态n（n≥m，后台准备期间仅允许前端追加事件，不能提前发布不完整未来事件）。它已经包含所有≤n的局部变化，因此直接计算当前L_n的重基，不向这个状态再重放(s,n]或(m,n]。已有观测索引还覆盖(m,n]，用于最终融合冲突检查。前端发布视图由后端prepared root_m、已有的未归档/未合入局部overlay(m,n]、本次修正场和最终接受的稀疏别名组成，不能为此复制或逐条扫描全部suffix。

ACK/commit marker明确携带source s、prepared m、frontend_commit_seq n、新global epoch和实际接受的融合操作。前端后续事件标记新epoch。后端协调器处理commit marker时，将自己的旧epoch归档流按顺序推进至n，再对该最新归档状态应用同一修正场及ACK中的融合操作；已在流中应用过的≤n事件不重复应用。若归档已至n则无suffix重放；否则只消费尚未摄入的有序事件，禁止从s重新执行整个流。只读prepared_m分支若单独物化，则其applied_seq从m开始，suffix仅按(m,n]应用一次。

每个归档对象/事件携带seq和local revision，消费水位单调；事件中坐标表达明确为锚点局部状态及source epoch/alias版本，不能把旧epoch绝对world坐标原样写入新epoch。归档协调器先完成旧epoch≤n和commit marker，再消费新epoch事件。局部overlay只有归档/物化ACK明确包含其seq后才释放。

坐标应用次数必须显式：prepared root_m包含本次修正后的锚点版本及apply epoch标记；只读锚点/host-local数据不再被第二次套用同一修正。旧epoch的局部overlay通过相应修正场重新解释一次。局部overlay保存对象当前D_i/host-local值及last_seq，是替换较旧归档值的状态，不是再叠加一次已应用增量；例如归档使用D_m C，当前活动pose使用D_n C，不得把D_m和D_n相乘或重放两次。派生world cache必须标记所用epoch和local revision，版本不符则只重建当前所需缓存。

这一过程是确定的状态重基/有序归档，不运行第二次PGO或全局BA。新的global epoch与archive seq不是同一个计数器。重复事件、重复ACK、跨会话数据有幂等/拒绝测试；未归档overlay大小及journal积压必须单独报告，不能假设不丢任务又永远固定内存。

### 重基数学与局部语义

本项目pose为world→camera。设后台优化前图节点姿态B_i，优化后C_i，前端当前姿态L_i；共同固定首KF gauge。局部残量D_i=L_i B_i⁻¹，则重基后L_i'=D_i C_i=L_i B_i⁻¹ C_i。更新发布后的全局锚点基姿态，保留前端最新D_i。

后台尚未覆盖的新KF沿现有相邻KF/anchor关系继承最近已覆盖祖先的修正；新普通帧保留当前anchor-relative关系。新增点跟随当前host，不退回旧快照。维护可解析的anchor父链/缓存，使活跃部分重基不需要遍历所有新尾部或全部历史；历史物化由后端执行。

点采用规范ID、版本化host及“图锚点坐标”q_h=B_h P，而不是绑定会被local BA移动的前端相机L_h。普通帧类似保存A_f=F B_h⁻¹。读取P=inv(B_h)q_h、F=A_f B_h、KF pose L_h=D_h B_h；PGO B_h→C_h时保持D/q/A，得到P'=inv(C_h)q_h=inv(K_h)P、F'=A_f C_h=F K_h，与原校正的P'=inv(L_h')L_h P、F'=F inv(L_h)L_h'实数代数等价。

B_h只随全局图版本变化。普通局部BA仍使用原world参数/残差，写回D_h=L_h_new inv(B_h)及selected point的q_h=B_h P_optimized；未优化point/普通frame自然保持world-fixed，不需要为了host相机L_h的局部移动去遍历补偿所有host对象。活动world cache保持原优化数值和版本。host选择规则仍为当前canonical观测最早有效KF，剔除/融合重绑q_k=B_k inv(B_h)q_h保持world不跳；没有host的点继续存world值，按原算法不套图修正。

独立语义不能遗漏：原StereoFrame.from_anchor在出生时存F inv(L_h)，局部BA不刷新，PGO时才刷新，EOF又用它初始化普通帧refine。可由A_f inv(D_h_frozen)表达，但D必须冻结于出生或最近一次PGO，不能用之后BA更新的当前D。普通frame保存birth值/epoch，host revision保存最近PGO的D快照；出生后未PGO用birth值，否则用最近PGO冻结D。原photometric patch reference与几何host是不同概念，不因host重绑丢弃patch。

主已独立计算100组一般非交换SE3样本，各项代数最大绝对误差约2.3e-15，并经独立Sol数学窄复核确认无指定边界反例。此验证不等于C++浮点逐比特等价或实测精度通过；原严格6+在线2项guard不变。所有修改world点/host入口，包括初始化/BA/多视三角化/fusion/EOF，必须同步q/host；实际第一阶段仍不改表示，B阶段才按独立计划实施。

本阶段不新增在线全局BA触发策略：在线全局优化仍为当前回环PGO，EOF仍执行原全局BA/全帧BA且由后端物化全图输入。在线全局BA同时改变点的host-local几何，需要单独定义点更新三方合并，本阶段不假称pose公式即可覆盖此问题。未来如开启在线全局BA，另立因素及协议扩展，不与本阶段混做。

### 融合与安全发布

后端产出pose修正和原规则下的融合操作计划；前端依据当前ObservationIndex检查受影响point pair，保留原同帧共同观测冲突规则、距离/视差门限、min-ID代表与观测去重顺序。新增观测导致某个merge不合法时跳过该merge，沿用原融合遇冲突skip行为，不重算PGO。

别名变更以稀疏overlay承载，引用上个已提交别名只读根；前端不clone整个parents数组。ACK携最终接受的操作，后端完成全量别名压缩/历史整理，再发布语义等价的压缩根，避免无限overlay链。正确区分语义epoch与纯存储压缩版本。索引覆盖未归档的新观测，不得因后台archive lag漏掉共同观测冲突。

前端在帧边界读取已就绪版本，检查session/base global epoch，准备最新局部依赖闭包的重基/cache更新/稀疏别名overlay。所有可能失败的分配/校验在commit前完成；一起切换局部状态、global revision handle与cache版本，再发送预备ACK。对应帧的所有消费者看到一致的global epoch，不能新pose配旧点/旧别名。

旧大对象保持后端所有权，随ACK交给后台回收；不得在前端shared_ptr最后一次释放时析构整张历史地图。GUI/输出通过冻结视图或快照工作，不拿前端可变引用跨线程。取消/异常/重启必须join或完成明确所有权转交。

前后全轨迹证据改由后台从带提交标签的冻结记录物化，保持可核对的before/after epoch与frontend seq；不在前端写全历史文件。不得通过删除证据或把必要前端工作移出计时区获得虚假加速。

### 在线输出和精度验收

新增append-only online_odometry轨迹，每帧仅记录首次对外输出的连续局部位姿、输入timestamp、frontend seq、global epoch。全局重基通过输出桥保持上一已发布局部位姿连续；后续相对运动来自当前估计，不用未来帧或GT。不重写历史记录。局部BA自身的真实估计调整保留，不能靠平滑隐藏误差。

连续输出桥的约定：内部当前pose为L_f=T_(camera←global)，桥H=T_(global←odom)，对外连续pose O_f=L_f H=T_(camera←odom)。初始化H=I。全局输出直接为G_f=L_f。地图完整形变仍由逐锚点修正场处理，H不是全图非刚性修正的替代。

在frame-boundary全局重基前取上一已发布帧r在当前状态的L_r和桥H；准备重基后对应L_r'，提交时同时设H'=inverse(L_r') L_r H。于是O_r'=L_r'H'=L_rH=O_r，消除仅由全局版本切换引入的输出跳变。多次连续提交同样保持该不变量；r的引用在本次提交中不能指向另一帧。下一帧f按正常前端估计得到L_f'后输出O_f=L_f'H'，所有普通运动来自实际估计。第一帧尚无r则以初始化帧作基准。

桥只在全局版本重基时更新，不用于平滑正常局部BA或重定位错误，不读取未来数据/GT、不回写历史首次输出；真实前端估计跳变仍进入记录。测试包含一般非交换SE3、点投影一致性、多次PGO、new-tail、当前frame边界、局部BA/重定位不触发桥更新，输出写盘采用同一rectification/体相机外参约定。

基准与候选使用相同输出定义与相同观测时刻：本帧常规局部估计/BA后，正常frame hook之前；重基不得被算作真实物体瞬移。原progress/trajectory评价维持原脚本/3555端点/3638 GT+44未评分支持。在线新增指标复用原固定1m端点评价，单独报告位移和旋转RPE，不冒充原6项。

## 分阶段交付及实验原则

A. 建立无行为变化的分项计时和在线输出基线，补齐ID/host/观测/依赖索引；局部BA保留原模型、全部历史边界因子、顺序和数值门限，只更换检索方式，单独验证效率与等价性。
B. 引入MapReadView、锚点表示、局部覆盖与后端历史归档，验证普通帧/点/融合/BA等价性后，切换到版本修正场+局部重基；先实验开关保留旧路径作为控制。解决旧对象回收、全图证据I/O及alias同步的前端停顿。
C. 基于分项测量，逐一评估前端缓存/工作区/因子结构复用与增量重线性化。第一阶段不减少关键约束、不降低特征数、不开关精度算法去冒充架构优化。真正增量非线性求解或固定窗口边缘化作为另一个因素；当前Ceres problem复用不称为iSAM2。

每批最多10轮、连续3轮无进展停止；一轮一个主要因素，保存raw、假设、编译/测试/相同benchmark、保留或回退结论。架构里程碑是多个必要模块的一个整体协议变更，不把多个无关算法调参夹进去。即使功能有效，精度guard不通过也只能保留实验开关，不作为默认最佳方案。

## 验证标准

- 有意义的单元/等价性测试：完整factor清单/顺序/常量块与旧BA一致；host换绑与局部BA不意外移动固定点/普通帧；非交换SE3、多轮提交、窗口迁移、新点/新KF/普通帧、观测剔除/融合冲突、别名压缩；前端seq持续推进而同一PGO仍可重基；任何非法/失败提交保持旧有效状态。
- 并发测试使用barrier：慢后端期间前端推进、所有KF被处理、单提交ACK、重复/错session拒绝、取消/排空/异常无死锁、后台线程无GUI回调、旧全局对象不在前端线程回收。
- 先format→format-check→build→相关测试；候选接纳前完整回归（现123项，新增项计入实际总数），CMake3.16使用正确build cwd。新增cpp每个≤500行，格式登记完整。
- 同一sealed Release binary/config/data，顺序短测再full MH01；原benchmark命令/参数不改动算法配置，仅追加明确的实验模式与诊断标志。旧实验原记录/协议不改；新批另预注册输入/源码/命令身份。
- 精度默认接纳：相对当前同步增强控制的原progress/final六项逐项不高于控制；新增在线连续前端位移/旋转1m RPE均不退步。无自动数值容差。速度相对现async参照与同步控制同时报告。
- headless与GUI结果分开：先在相同headless基准比较，声称本地桌面实时前还须MH01 GUI运行验证，不能用headless结果替代桌面结果。profile自写开销按前一轮口径单独披露，不能隐藏新增必需前端工作。
- 目标mean/p95≤50ms，另单独报重基prepare/commit/清理max、排队延迟/worker耗时/CPU/RSS/完整wall；未达目标如实报告，不将最终BA计入前端或从系统总耗时删掉。
- 保留EOF frontend_finished、排空后的progress、最终trajectory；先完成MH01实时和回归/精度验收，再进行MH01+KITTI00最终测试；不提前启动KITTI重负载。

## 修改范围、预计规模和风险

主模块：euroc types/CLI/pipeline、stereo_optimizer及point/frame访问、graph correction、map fusion、async types/backend/session/worker、anchor/local-map/relocalizer、trajectory/runtime snapshot输出、CMake与相关测试。新增map index/state/read-view/revision/rebase/retirement职责按类拆分。

这是分阶段的中大型重构，初估总计20–35个源码/头文件及相关测试/文档，约3000–6000行新增或调整；正式实施计划按依赖与实际接口缩小单次范围，不承诺一次改完。A阶段预计4–8个算法/接口文件加测试；B阶段侵入最大；C依据profile逐因素决定，不预先混入求解器替换。

风险：锚点表示改变舍入/因子顺序、融合后观测语义、固定历史边界约束遗漏、输出局部/全局坐标混淆、异步调度改变接受回环与ATE、后台反馈延迟与内存增长。以旧路径等价性和实际精度guard约束，不以架构形式漂亮作为验收。

## 资料与记录

事实记录 experiments/frontend-backend-separation-261024/{task_plan,findings,progress}.md。前一轮实际结果 docs/experiments/2026-10-24-async-loop-results.md。
增量方案仅作后续研究参考：GTSAM https://borglab.github.io/gtsam/isam2/ ，https://borglab.github.io/gtsam/incrementalfixedlagsmoother/ ；iSAM2原论文 https://www.cs.cmu.edu/~kaess/pub/Kaess12ijrr.pdf 。

独立设计复核结论：版本水位/幂等消费与连续输出桥两项问题已关闭，当前范围无实质未决问题。具体代码组织和线程调度在确认后由writing-plans展开，所有权/数学/验收约束不变。
