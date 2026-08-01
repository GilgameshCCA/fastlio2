# HANDOFF

## 当前阶段

第五期“ROS 2 薄适配层最小完整纵向闭环”已经完成生产实现、统一验收、
V15a/V15b、集中式文档和唯一归档。全部任务均已完成；决策和证据见
[五期重构任务](重构文档/重构执行文档/归档/五期重构任务.md)。

实现检查点为 `722940edfdea002a8f5ac4dc4b4998a098b17bb9`，主题为
`refactor(phase5): add ROS 2 adapter vertical slice`。独立
`ros2/fast_lio_ros2` ament 包只消费已安装的 `fast_lio::core`；ROS 1
同步入口、参数和资源继续保留为冻结回归，不在第五期退役。完整交付由主题
`milestone(phase5): validate ROS 2 adapter vertical slice` 的本地 Git
里程碑唯一定位。

## 最近交付与验证

- 新增 Mid-360 `CustomMsg`/IMU 纯输入适配、32 项 identity 参数、固定
  topic/frame/QoS、容量 `Q=4` 的丢旧留新结果队列、统一序号事件通道和单
  输出线程。核心 callback 不执行 ROS 转换、发布、日志或文件 I/O。
- 新增 Odometry、TF、两路有效点云、两个只 advertise 点云、最近 1000
  pose 的 Path、有限 PCD 分段、流式状态/timing 文件、结构化日志、launch、
  GDB launch 和 RViz 2 资源；消费故障按固定 sink 顺序、mask 和水位受控
  截断，不在失败 sink 后继续输出。
- 全新目录 Release 核心 13/13、严格 ASan/LSan/UBSan 核心 13/13、ROS 2
  Release 20/20 和 ROS 2 ASan/UBSan 20/20 通过；两组 ROS 2 都实际执行
  120 条断言且 0 skip。tests-on/off 安装消费、安装后 launch/SIGINT、
  CycloneDDS 和 Fast DDS 端到端均通过。
- ROS 1 全新工作区保持精确 8 项 xUnit、32 参数、8 topic 和摘要
  `536b0d4958ef`。ROS 2 迁移参考、运行契约、日志 manifest 与 SHA 验证器
  均通过。
- 定向长期测试 4/4 通过；Debug Helgrind 三条目标路径为 `0 errors`。
  TSan 因宿主运行时不可用，未伪装为已取得证据。
- 用户提供的 87.54 秒 Mid-360 录包以 1.0× 通过公开核心 oracle 和安装后
  ROS 2 节点：874 帧 LiDAR、17479 条 IMU 全部接受，产生 871 组状态、
  Odometry 和两路点云；状态/轨迹与冻结参考一致。节点 CPU `38.470 s`、
  峰值 RSS `163620 KiB`，18 个 PCD 分段共 2620696 点。
- V15a 完整实现审查已关闭结果 sink 副作用标志、PCD 异常安全、参考校验
  演进源哈希和无用配置等问题，结论为 0 blocking、0 major。两份用户
  patch 和未跟踪录包未进入实现提交。
- V15b 从第五期正式起点复核完整净 diff、逐提交 patch、任务状态、集中式
  文档、链接和机械归档候选，结论为 0 blocking、0 major；任务书只在
  `重构执行文档/归档/` 保留一份。

## 风险与下一步

- 第五期没有未完成项。后续若要验证 72 小时、多场景真值、其他 ROS 2
  发行版/RMW，或治理地图/ikd-Tree 与完整进程内存，应建立新的独立阶段，
  不回填为第五期已经证明。
- 实测环境仅覆盖 Ubuntu 22.04 上的 ROS 2 Humble、rclcpp 16.0.19、
  livox_ros_driver2 1.2.6/Livox-SDK2 v1.3.1，以及 CycloneDDS 1.3.4 和
  Fast DDS 6.2.10；不能外推到全部 ROS 2 发行版或 RMW。
- 真实录包没有独立真值且时长有限，不证明定量定位精度、跨场景鲁棒性或
  72 小时稳定性。TSan 未运行；Helgrind/压力/Sanitizer 不能替代完整的
  数据竞争自由证明。
- 第五期只给适配层拥有的队列、Path、单个 PCD 分段和流式 timing/状态
  历史建立上界；地图、ikd-Tree、DDS、Driver2、文件总数和磁盘占用不在
  此上界内，不能宣称完整进程内存或长期磁盘占用有界。
- 单输出线程的停止只约束待处理工作单元数，不承诺不可取消的 DDS 或文件
  调用具有硬墙钟上限。Q 满时被丢结果会一致缺失于 ROS、TF、Path、PCD
  和 timing；DDS message-lost 在两种实测 RMW 上均只能报告 `unknown`。
- `AGENTS.md`、`重构已完成内容总结.md` 的阶段前用户修改及未跟踪
  `mid360/` 必须继续保持原样，不得进入第五期最终里程碑。
