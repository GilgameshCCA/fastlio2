# HANDOFF

## 当前阶段

第六期“地图/ikd-Tree 内存边界与 ROS 2 生产进程内存闭环”已经完成生产
实现、验收、V16a/V16b 审查、独立文档、最终里程碑和任务书归档。
实现检查点为 `168faab64145720d1ec8d07110185a6098ae0199`，主题为
`refactor(phase6): bound map and process memory`。阶段决策、任务状态和证据见
[六期重构任务](重构文档/重构执行文档/归档/六期重构任务.md)。完整交付由
主题 `milestone(phase6): archive map and process memory governance` 的本地
Git 里程碑唯一定位。

第六期保留 ROS 1 同步入口和精确回归；ROS 1 退役与根构建收口仍属于后续
独立阶段。本期不包含 72 小时稳定性、磁盘配额、Driver2/rosbag 独立进程
内存或任意 ROS 2 发行版/RMW 的通用上界。

## 最近交付与验证

- `MappingConfig::maximum_published_map_nodes` 固定为构造期不可变的
  `80000–500000`，默认 `500000`；地图同时存活非哨兵节点上限为配置值的
  2 倍。预检失败原子拒绝，已有部分提交后触顶进入
  `TerminalFaultReason::kMapCapacity`，不静默丢更新。
- `MapMemoryStatistics` 通过公开只读状态报告已发布、重建候选、待删旧树
  和合计物理节点及高水位，并报告重建日志当前量/高水位/上限。删除缓存与
  scratch 容量由内部测试接缝单独核对。ikd-Tree 重建操作日志固定为
  262144 槽，满载闭合为状态返回和上层 fail-stop。
- 最近邻查询使用调用方拥有的固定 `K=5` 结果与 `2*K` 查询堆；
  `ScanToMap` 只按本帧点数激活已保留的近邻 scratch，避免逐点分配和
  80000 点容量的无条件页触碰，同时保持近邻顺序、平方距离和点面判断顺序。
- 冷会话替换保持候选构造、原子提交、旧会话释放，峰值最多两个 owner；
  启动失败、正常停止、容量 fault 和反复替换均有定向验证。
- ROS 2 Path/PCD/状态/timing 输出改为复用保留缓冲；PCD 使用原生文件描述符
  流式写入，状态与 timing 行由调用方字符串缓冲复用，消除热循环临时
  `ostringstream` 的持续 allocator residency。
- 全新核心 Release 构建/安装列出 29 项且无 disabled；严格
  ASan/LSan/UBSan 核心 23/23 通过，ROS 2 Release 快速套件 21/21 通过。
  最近一次相关复验包括 mapping/allocation/session 3/3、并发/session 2/2，
  以及提交前后 runtime output 1/1。
- 最终一次 CycloneDDS 安装后节点长测完成 60 秒预热和 600 秒评估：3000
  样本、20 个非重叠窗口、130 次冷会话替换、6600 帧 LiDAR 与 66000 条
  IMU。RSS 最大/P99 为 `40980/40976 KiB`，95% 斜率上界
  `41.60 KiB/min`；PSS 最大/P99 为 `34121/34117 KiB`，斜率上界
  `41.88 KiB/min`；正常退出为 0，容量故障进程按约定退出 1。
- V16a 已从规划检查点审查生产、公开头、构建、测试、fixture 和工具，结论
  为 0 blocking、0 major。两份用户 patch 指纹及只读 Mid-360 录包的权限、
  大小与完整 SHA-256 均保持不变。

## 风险与下一步

- 按用户 2026-08-03 的“减少测试、尽快收尾”授权，最终格式化修复后只执行
  相关单测和 1 次 CycloneDDS 长时受驱动验收；没有再执行三次重复、无输入
  对照或 Fast DDS 长时验收，也没有重跑完整 Release/Sanitizer/ROS 1/ROS 2
  矩阵。先前通过证据继续作为回归依据，但不能把这次缩减复验解释为双 RMW
  的最终重复证明。
- TSan 目标可以构建，但宿主 TSan runtime 不可用；已执行的 Helgrind、
  Sanitizer 和定向并发压力不能证明完整数据竞争自由。
- 具体 RSS/PSS 数字只属于本机 Ubuntu 22.04、ROS 2 Humble、当前依赖和
  CycloneDDS 条件，不是跨发行版、RMW、输入或硬件的通用进程硬上限。
- 第六期约束项目地图、会话和适配层保留内存；DDS、Driver2、rosbag、其他
  进程、输出文件总数及累计磁盘占用仍不在边界内。真实录包没有独立真值且
  时长有限，不证明定量定位精度、跨场景鲁棒性或 72 小时稳定性。
- 第六期没有未完成项。后续若推进 ROS 1 退役与根构建收口，应建立独立
  阶段并重新确认范围；当前交付不 push、不创建 PR、不发布或部署。
- `AGENTS.md`、`重构已完成内容总结.md` 的阶段前用户修改及未跟踪
  `mid360/` 必须继续保持原样，不得进入第六期最终里程碑。
