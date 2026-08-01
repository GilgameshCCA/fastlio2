# HANDOFF

## 当前阶段

第五期“ROS 2 薄适配层最小完整纵向闭环”及其匿名审查整改已经完成实现、
复验、独立文档收尾和归档。原阶段决策与证据见
[五期重构任务](重构文档/重构执行文档/归档/五期重构任务.md)，整改判断、
修复和复审记录见
[五期匿名审查整改任务](重构文档/重构执行文档/归档/五期匿名审查整改任务.md)。

第五期实现检查点为 `722940edfdea002a8f5ac4dc4b4998a098b17bb9`，主题为
`refactor(phase5): add ROS 2 adapter vertical slice`。独立
`ros2/fast_lio_ros2` ament 包只消费已安装的 `fast_lio::core`；ROS 1
同步入口、参数和资源继续保留为冻结回归，不在第五期退役。匿名审查两次代码
检查点为 `c473567526391f4e67fc33dad5c642d36da715dc` 和
`5300b133cb59a951c0985766461f175a54a0d03c`；整改完整交付由主题
`milestone(phase5-review-fix): archive anonymous review remediation` 的
本地 Git 里程碑唯一定位。

## 最近交付与验证

- 新增 Mid-360 `CustomMsg`/IMU 纯输入适配、32 项 identity 参数、固定
  topic/frame/QoS、容量 `Q=4` 的丢旧留新结果队列、统一序号事件通道和单
  输出线程。核心 callback 不执行 ROS 转换、发布、日志或文件 I/O。
- 新增 Odometry、TF、两路有效点云、两个只 advertise 点云、最近 1000
  pose 的 Path、有限 PCD 分段、流式状态/timing 文件、结构化日志、launch、
  GDB launch 和 RViz 2 资源；消费故障按固定 sink 顺序、mask 和水位受控
  截断，不在失败 sink 后继续输出。
- output worker 非成功终止现在先发布 terminal snapshot，再由节点关闭输入和
  自身 ROS context；`spin()` 无需 SIGINT 即可返回，主程序返回非零，且输出
  线程不调用会 self-join 的 `stop()`。非法核心配置在任何运行文件截断和
  publisher 创建前失败，既有日志文件保持不变。
- 根 ROS 1 与新 ROS 2 manifest 已统一为 GPLv2；ROS 2 显式声明
  `builtin_interfaces`，安装空间包含根许可证。并行 node 测试目录使用
  PID 与进程内计数隔离；无生产数据源的 discontinuity、LiDAR/IMU
  delivery-gap 状态、日志分支和测试注入已删除，端到端 gap 只由验收工具
  计算。
- 全新目录 Release 核心 13/13、严格 ASan/LSan/UBSan 核心 13/13、ROS 2
  Release 21/21 通过；第五期基线 ROS 2 ASan/UBSan 20/20 仍成立。
  tests-on/off 安装消费、安装后 launch/SIGINT、无 SIGINT 故障退出、
  CycloneDDS 和 Fast DDS 端到端均通过。日志契约现包含 29 个可达 reason。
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
- 匿名初审指出的 1 项 blocking、2 项 major 均已关闭；复审新增的并行测试
  隔离已修复，不可达诊断状态已按“不支持即删除”收敛。整改最终 diff、
  文档、链接与归档复核为 0 blocking、0 major；整改任务书只在
  `重构执行文档/归档/` 保留一份。

## 风险与下一步

- 第五期及本轮整改没有未完成项。后续若要验证 72 小时、多场景真值、其他 ROS 2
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
  end-to-end delivery gap 是验收工具指标，不是生产节点诊断字段。
- `fast_lio` 仍是仓库外安装的纯 CMake package，ROS 2 consumer 继续通过
  `find_package(fast_lio CONFIG REQUIRED)` 使用它；没有把它机械声明为 ament/
  rosdep 依赖。跨机器或移动安装前缀的部署契约和可重定位验证若有需求，应在
  后续独立阶段明确，不在本次故障整改中扩展构建模型。
- `AGENTS.md`、`重构已完成内容总结.md` 的阶段前用户修改及未跟踪
  `mid360/` 必须继续保持原样，不得进入第五期最终里程碑。
