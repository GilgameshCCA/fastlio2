# HANDOFF

## 当前阶段

一期交付由 annotated tag `phase1-final` 标识。二期“输入与 IMU 前端
核心化”及匿名评审后的 `phase2-review-fix` 均已完成实现、验证、文档、
归档和完整 diff 审查。二期原实现检查点为
`72ceb58dcac418a05b5a54cb1a03d4bb006f5e77`，复审修复实现检查点为
`8c91b2a02e0eb74ceae247bad7f1bf21987435fa`；最终修复交付由主题为
`milestone(phase2-review-fix): close anonymous review findings` 的当前
里程碑 commit 唯一定位。

阶段记录见[已归档二期任务](重构文档/重构执行文档/归档/二期重构任务.md)
和[已归档二期复审修复任务](重构文档/重构执行文档/归档/二期复审修复任务.md)。

## 最近交付

- 删除 `ImuProcessor` 中不参与初始化、预测或去畸变的首帧 LiDAR 时间
  setter、成员、有限性检查和测试镜像；首帧时间仍由 ROS 协调状态保存。
- `MeasurementStatus` 收窄为 `kReady/kNotReady`；处理器真实的
  `initializing/propagated_to_end/fault` 三态保持不变。
- `EpochCoordinatorState` 的 durable/pending 字段全部私有化；节点和测试
  只能取得不包含 pending 事件的 durable 值快照，状态变化仍只走生产函数。
- `fast_lio::core_frontend` 及其安装 package 不再传播 OpenMP；内部
  IKFoM/IMU 与 ROS 节点仍保留真实 OpenMP 依赖。
- 点云/IMU 复制优化、`0.020001 s` IMU 间隔和 ROS subscriber 队列
  `200000` 均未修改：前者需要先建立真实帧性能基线，后两者需要真实时间戳
  抖动和积压证据。

四项固定默认容量仍为 queued+pending `20` 帧、单帧 `80000` source
points、queued+pending `400000` source points、队列 `1000` 条 IMU，
全部 inclusive 且不新增 ROS 参数。

## 验证结果

- 全新无 ROS Release 配置、构建和核心 CTest `3/3` 通过；19 项二期
  fixture SHA-256 保持不变。
- 安装树仍精确为 4 个公开头、2 个静态库和 4 个 CMake 文件；导出文件
  不含 OpenMP。仓库外 consumer 在禁用 `find_package(OpenMP)` 时完成
  配置、构建并运行退出 0。
- 三个核心二进制在严格 ASan/LSan/UBSan 环境直接通过。
- ROS/catkin Release 全构建及固定 8 项 xUnit 通过：8 tests、0 errors、
  0 failures、0 skipped；接口 guard 仍为 32 个参数、8 个 topic、
  canonical 摘要 `536b0d4958ef`。
- 从固定起点 `6aefe2c5cd32c0d012c32c50b6999b370b745d1b` 起算的修复
  diff 终审为 0 blocking、0 major；`git diff --check` 和 Python 语法通过。
- 用户维护的 `AGENTS.md` 未被改写或提交。

## 当前风险与下一步

- 尚无真实 Mid-360 录包；现有证据不覆盖真实定位精度、完整地图输出、
  长时积压或时间戳抖动。
- 独占测量组当前仍为故障原子性复制点云，前端仍逐项复制 IMU；只有建立
  真实帧耗时、分配和 RSS 基线后，才评估移动消费或双缓冲。
- 核心队列有界不代表 ROS subscriber 队列有界；改变队列 `200000` 或 IMU
  间隔策略前，应先用真实录包测量回调积压、突发量和原始时间间隔分布。
- 当前里程碑未推送、未建 PR、未发布或部署。开始下一阶段前应建立新的阶段
  任务文档；若先做性能/运行期风险工作，应先采集上述真实基线。
