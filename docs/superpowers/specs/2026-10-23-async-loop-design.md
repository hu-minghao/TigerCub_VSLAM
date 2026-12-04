# 异步双目回环与前端安全更新

规划与关键审核GPT-6.1 Sol，C++实施/局部调试/实验implementer GPT-6 Luna。用户已确认共享关键帧队列、前端不等待回环、后台图优化成功后更新前端；保留全部任务、图像有界缓存/按需重读；序列末排空队列再最终优化；前后台耗时分开报告。此为独立架构任务，旧三连败批次保持停止，不重写旧结论。

## 意图和约束

仅MH_01，真值只评价，不跳前端帧，不丢关键帧任务。后台唯一拥有detector/index/features/graph及其别名快照，前端唯一拥有live frames/points/keyframes/fusion/relocalizer。严禁后台保存live容器引用、后台调用UI builder、盲目swap旧全图快照、长期持锁做检测/求解。C++17，每cpp<=500行。所有新增代码纳入format覆盖。

--async-loop-closure为显式实验开关，必须同时有--global-loop-closure；--baseline清除此开关。无词典/不可用FBoW/不兼容refine-map或detect-only应在输入输出前报错。未启用时保留同步原路径。ROOT当前没有前批profile flags，不移植旧失败因素。

## 队列与后台状态

FIFO无丢弃关键帧metadata队列。每包携带StereoFrame值拷贝（ID/时间/位姿/observations）、与上一关键帧的相对里程计测量、前端已提交epoch。最多8个排队任务持有左右图独立只读clone，超出者保存frame ID，由后台自己的EurocReader重读；前端不等待队列容量。队列mutex仅保护push/pop、状态和结果槽，图像clone/检测/PGO在锁外。允许元数据积压但必须记录队列长度/峰值/等待时间/缓存图像数；不声称长期后台吞吐已实时。

后台图按实际frame ID到节点序号映射，只用关键帧节点，不创建伪普通帧。节点0以首包pose初始化；后续测量E=T_previous_world * inverse(T_current_world)，新节点pose= inverse(E)*T_previous_graph。里程计边沿用原sigma .03m/.01rad，loop边沿用 .06m/.015rad，原OptimizeStereoPoseGraph迭代50。复用GlobalLoopDetector与VerifyStereoLoop原阈值/顺序/RNG隔离。每次候选图优化无副作用准备，成功结果携带所有已处理关键帧的before/after pose、geometry、solve stats、proposal sequence、base committed epoch。

最多一个待提交proposal；后台等待前端ACK时前端继续跟踪。ACK接受后才提交后台候选edges/poses、detector.Accepted、别名副本和accepted event；拒绝不增加成功数且不保留候选loop edge。排队旧epoch输入仍可按相对里程计处理，不按前端每次BA变动废弃所有结果。只允许本会话已提交epoch链，重复/不匹配ACK与proposal必须拒绝。候选按现同步逻辑依次验证，第一次成功提交后break，每关键帧最多一次accepted。

## 修正发布和数学约定

CameraPose为world到camera，Compose(a,b)=a*b。结果中旧图pose B_k、新pose C_k，当前live keyframe L_k；保留期间局部BA变化，应用 L'_k = L_k * inverse(B_k) * C_k。等价世界点变换S_k=inverse(C_k)*B_k。snapshot后新关键帧沿最新已校正节点传播同一世界修正，保持新增链相对运动；不覆盖新增vector tail。普通帧保留其当前anchor相对量，地图点按首次关键帧观测作为host，复用ApplyStereoPoseGraphCorrection保持其既有约定；不增加不必要持久host字段。

前端在下一帧计时范围内先取proposal，校验session/sequence/base epoch、节点覆盖/顺序、SE3有限与geometry/ID有效。基于**当前live状态**构建候选frames/points/fusion，计算全体live keyframe新pose，调用原图修正和已验证fusion matches；relocalizer按当前entries准备pose更新，最后无异常swap/CommitPoses发布，epoch+1。普通跟踪/局部BA同属前端线程，准备和发布期间无并发写，故新增状态不会丢失。

重要工程裁决：当前数据表示是可变vector而非持久地图，完整修正/融合的准备阶段仍发生在前端安全点，可能有线性成本；真正发布为短swap，不把整段准备隐瞒成零耗时。必须分别测量prepare+commit总耗时和发布耗时，均计入front latency。若过慢，后续再深化为分块不可变地图，不能用只测swap冒充瞬间更新。检测与PGO始终后台执行。成功才更新；验证/分配失败live和epoch不变，后台收到拒绝。

## 生命周期与可观测性

开始/重启创建独立worker与generation，旧worker先cancel/join再销毁。析构不抛，未完成结果不得在新会话提交。异常通过exception_ptr传给前端，不吞掉。线程外不访问Qt控件或RuntimeSnapshotBuilder；事件由前端poll并调用既有hooks。取消不排空，快速请求终止并join；正常末尾CloseInput，前端持续poll/ACK直到idle后join，之后才写online final map并跑原global BA/joint BA。worker不能在持队列锁时等ACK/求解/调用取消检查。

输出async_frontend_profile.csv（每帧front total含enqueue和apply、enqueue/apply/publish ms、queue/processed/accepted、epoch），async_loop_profile.csv（task ID、wait/work/geometry/PGO时间等），async_summary.json（processed/queued/cancelled、peak queue/cache、accepted/applied、drain time、worker吞吐）。global_loop_events.csv和回环matches/轨迹证据保留合理对应关系；失败/提案不可写accepted=true。run.json包含async flag、入队/完成/提交计数。GUI沿原布局，异步事件前端转发；关闭/重启无悬挂线程。

## 验证

先独立queue/slow worker不阻塞enqueue、FIFO/no-drop、图像clone隔离和cache bound、异常传播、pending ACK期间可enqueue、CloseInput/drain泵ACK、防死锁cancel/destructor。图/geometry依赖可注入fake处理器以确定性覆盖，不依赖数据集随机出现回环。

修正测试覆盖：proposal后新增普通帧/关键帧/点与局部BA改动保留；per-node非均匀SE3及新增链传播、投影/相对位姿不变、fusion aliases/最新relocalizer entries更新、NaN/非法ID/重复/旧epoch拒绝且live逐值不变。新测试必须真实触及异步机制，不只调用同步函数冒充。

format→format-check→build→related tests→full registered CTest（CMake3.16必须cwd进入build，No tests found不算成功）。完整验证后才ROOT移植批准路径，并再次format/check/build/tests。不改用户已有源码无关内容。

实验：先同一候选binary在纯baseline/sync增强/async增强三配置各400帧，核对差异只有明确功能开关；不混prefix精度与full结果。再同参数sync→async各唯一full3682、原3555固定1m endpoints/3638GT+44未计分；终末优化前后各APE/RPE均报告。原六指标strict比较不放宽，失败如实保留，不声称精度改进。前端mean/p95目标50ms，同时报告max、真实读入/处理吞吐、队列延迟/峰值/排空、总CPU/RSS、后台耗时。因架构调度改变，完整精度不预设与同步bitwise一致；开关保留实验性质直到评价通过。无KITTI，未达实时不启动双序列最终测试。

## 独立设计审核后的实施裁决

- 共同固定首KF gauge为显式契约，proposal首节点ID必须匹配session/live首KF；B0/C0/live0在小数值误差内一致。禁止独立world chart重置，失配整体拒绝。测试非交换SE3、连续两轮成功提交，中间局部BA与新增KF。原六指标strict评价阈值不变。
- ACK中fusion_snapshot用shared_ptr<const StereoMapFusion>，在候选事务全部准备好、live发布前make_shared；事件也预构造。Apply可增可选committed_fusion out参，最后只move。Worker Acknowledge按值接收再move至预设optional，不复制strings。
- Worker Publish在接受ACK后不得先分配accepted event而阻止后台图提交；后台先noexcept move提交graph/epoch/fusion，再RecordEvent。最终accepted事件仅在前端确已生效、后台已确认后产生。前端是唯一ACK调用者，session取消由其作用域控制，保证TryTake到提交期间不会被另一调用者修改pending序号。
- 线程槽限制下复用同一个Luna implementer顺序完成T1/T2/backend/integration，避免主Agent代写C++。独立Sol review已数学准入，代码仍需后续复审。

## 最终审核裁决

局部BA后、关键帧入队前必须async fusion.Synchronize，保持旧ID重定位坐标正确。所有新integration测试纳root格式列表。BeforePublish可选回调在候选地图/缓存/ACK快照完全准备后且live swap前写before_graph/after_graph证据；只前端读live，IO成本计apply，IO异常发布前保持live不变。Session携rectification，不从backend跨线程取reader状态。

EOF使用暂停+取消checkpoint（optimization优先），每drain轮只调用一次，避免单步双消费。验证拒绝可NACK后继续；资源分配失败(bad_alloc)按fatal处理：发布前保持live原状，异常上抛并取消/Join整个会话，不承诺NACK后继续运行。此前“分配失败也NACK继续”的表述由本裁决替代。

benchmark有效性与目标达标分开：evaluator exit1且passed=false可表示目标miss的有效结果；必须原JSON complete/support/finite及3555固定端点均有效。端点失败/文件missing/工具异常视为执行无效，driver非0且停止后续；目标miss不能伪装native失败，也不能称达标。
