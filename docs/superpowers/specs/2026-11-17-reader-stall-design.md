# 在线读图停顿修复

用户明确要求解决读图500ms卡顿，并回复“继续”。本方案为该修复的有界输入准备机制，沿用已确认针孔矫正/鱼眼原始流程，无新 CLI 配置分支，不涉及 M2 建图工作。

## 证据与因果范围

3949bc4 的 MH_01 记录read最大500.17ms；Reader只含左右imread和两次remap。独立实际Reader两遍7364帧对max9.92ms，不能复现历史峰值。真实pipeline诊断副本2600帧重现read276.46ms，其中左imread272.97ms、线程CPU2.79ms、ru_inblock88、主动上下文切换1；remap亚毫秒。证据指向读取期间等待，不能将其解释为计算量暴增。

额外strace400帧未重现长调用，原样保留；不能回溯断言旧500ms精确发生在哪个系统调用或是哪一项外部存储/内存竞争。本次修复明确针对“同步输入等待直接串入跟踪线程”，不声称修复任意磁盘停顿。

原始每帧read/compute轨迹的队列回放：容量8仍有215.76ms等待，容量16可覆盖此次慢帧波形；不能据模拟代替真实修复验证。生产不读取这份轨迹，不用GT调参。

## 实现选择

新增 StereoImagePrefetcher，由 ProcessEuroc 在线段拥有，独立单生产线程按递增 ID 调用原 EurocReader::Read。容量=min(16,32MiB/双目8位帧字节)，最少1，包含生产中图像；单帧大于预算时仅保留1对，额外当前/上一帧仍是原有tracking状态。reader维度已校验，容量计算防溢出。没有全序列预加载或无限队列。

用 Loader=std::function<StereoImages(int)> 作为内部输入 seam，生产绑定真实reader，测试可控制文件阻塞。producer仅返回图像与曝光，不调用tracker/backend/hooks或修改OpenCV全局线程数。reader/model/rectification在其生命周期内保持不变，worker停止后才能进入离线随机Read或销毁reader。

Next只能按期望ID消费；返回独立值记录，cv::Mat共享所有权随消费者存活，worker不复用或改写已发布buffer。不跳帧，不采用未来状态估计。源异常标注原frame，先交付此前合法图像，在请求该frame时重抛，不提前破坏暂停/单步的当前有效帧。

容量满则生产等待。Stop可重复、唤醒所有队列等待并join；析构不throw。Next等待时在消费线程轮询已有cancel_checkpoint（锁外），不在worker调用UI/hooks。不可中断正在进行的底层Read，Stop可能等待该次Read结束，这是显式限制。异常/取消全路径join，不detached线程。

队列仅用于archive replay结束后的在线顺序段；完整replay时允许空范围、不起无用worker。在线结束前显式Stop，确保最终优化随机读图与producer不并发。

## 计时与可观察性

保留 frontend_total_ms 的原帧范围和已有列。read_ms仍测前端获取该帧图像的实际调用耗时，现在包含Next等待而不是worker物理读取。明确文档说明此语义；新增profile-only image_input.csv逐帧记录frame、source_read_ms、acquire_wait_ms、queue_depth，source_read_ms包括实际原Read全部工作（文件/解码/矫正），不能被丢弃或伪称变快。

无论profile是否开启，都输出image_input.json：模式、范围、容量、字节预算、读取/消费数、峰值缓存、总/最大实际读图耗时、总/最大消费等待、stop/join耗时。producer准备、启动和排空包含在run总耗时；不以移出frontend_total证明总工作消失。正常最后一帧后不再读取范围外图像，无隐藏尾部剩余读取。

日志主线程写入/flush；worker不碰已有FrontendTelemetry。每帧日志开销仍在frontend_total范围。初始Next等待保留在第0帧，无预先阻塞暖机来隐藏首帧延迟。满队列不忙等；默认消费顺序唯一。

## 验证与范围

新增类cpp≤500行，必要时输入日志单独成模块。更新源码/format/test清单。TDD覆盖：有界队列、像素/曝光/ID等价、堵住未来loader时已准备帧照常交付、未来异常延迟到对应帧、错序不消费、空范围、满队列Stop、等待cancel、重复Stop、range限制、buffer保活。

真实两模型Reader测试以及生产ProcessEuroc profile开/关/短范围/replay/GUI暂停单步重启验证。保留慢输入可控测试；不用严格微秒阈值写易抖测试。以事件闩锁控制等待，外层合理超时只防死锁。

每轮只改输入交付这一主要因素，最多10轮、连续3轮无进展停止。最终按原前端计时和新增实际I/O计时比较MH及raw完整序列，记录精度/完整性，不为了消除read_ms峰值隐藏worker工作。物理I/O超过缓冲能力时仍可能等待，报告限制而不丢帧或返回过期图像。

预计8–12文件、400–700行含测试；主要为stereo_image_prefetch.{h,cpp}、image_input_log（如拆分）、euroc_pipeline.cpp、测试和CMake；EurocReader图像算法保持原样。
