# HANDOFF

## 当前阶段

三期“同步式下游算法核心化”已完成实现、统一验证、V10a/V10b 审查、
集中式文档、归档和最终 Git 里程碑。冻结参考 commit 为
`d7a2d01135912a37ee2f76456f1d88ce92fcc7c4`，实现检查点为
`1e33b4788e21ac2d22996a3def7e6edf2a3ed2af`，D3-12 的 ikd-Tree 子模块
提交为 `3f5917ed7ca2e1f0b61485825e1b998b4fb3f720`；V10b 的测试接缝修复
提交为 `bcfe65a69cc0d0708774200ba41292398a63d9da`。

用户已确认 D3-2 至 D3-12：D3-5/D3-9 联合采用成功输出原子性优先的
方案 A，D3-10 拒绝兼容未定义 scratch 越界，D3-11 采用方案 B 发布当前
更新后协方差，D3-12 采用方案 A 释放静态根哨兵。最终机械归档和里程碑
操作已按预授权完成。完整任务、证据和权衡见
[已归档三期重构任务](重构文档/重构执行文档/归档/三期重构任务.md)。

## 最近交付

- 新建内部 ROS-free `fast_lio_core_mapping`，由 `MappingEngine` 独占 EKF、
  `ImuProcessor`、局部地图/ikd-Tree、点面匹配和逐帧 scratch；传播证明、
  结果视图、故障及逻辑输出阶段均通过闭合值契约返回。
- `src/laserMapping.cpp` 已只保留 ROS 1 参数、调度、发布、TF、日志和 PCD
  职责；ROS 协调层只核对 group/epoch 传播证明并锁存 fault。
- 冻结 fixture 已实际回放坐标变换、四类降采样边界、地图/FOV/近邻/插入、
  测量模型、完整 IEKF `x/P`、当前协方差、控制流和两类 fault。
- IKFoM 动态测量回调支持实例安全 callable；ikd-Tree 在重复 Build 和
  析构时释放静态根哨兵，不改变真实节点或查询/删除/插入结果。
- V10a 的 5 组实现 findings 和 V10b 的 1 组测试接缝 finding 均已关闭，
  当前为 0 blocking、0 major、0 minor 未关闭。

## 验证结果

- 全新无 ROS Release CTest 精确 `4/4` 通过；严格
  ASan/LSan/UBSan 同样 `4/4` 通过且无报告。
- 10000 组确定序列状态有限、预热容量不增长，固定扫描分布下地图有效/
  总节点最大值均不超过 45；79,999 点近容量降采样通过。
- Valgrind 逻辑路径全部通过，definite/indirect leak 为 0；仅观察到
  608 字节 libgomp TLS 的 possible leak，严格 LSan 无泄漏。
- TSan 探针在当前宿主启动即报告 `unexpected memory mapping`；替代的
  并发重建压力及构造/查询/插入/析构生命周期通过，不声明数据竞争自由。
- ROS/catkin Release 的 FAST_LIO 节点和测试目标构建通过；精确 8 份
  xUnit 汇总为 8 tests、0 errors、0 failures、0 skipped。接口 guard
  保持 32 参数、8 topic、摘要 `536b0d4958ef`。
- 测试关闭的生产映射归档不含测试接缝符号；安装树未新增映射、IKFoM 或
  ikd-Tree 文件。两份受保护用户 patch SHA-256 保持不变。

## 当前风险与下一步

- 尚无真实 Mid-360 录包；现有证据不覆盖真实定位精度、完整地图输出、
  长时积压或时间戳抖动。
- 当前宿主无法形成有效 TSan 结果；即使替代并发压力通过，ikd-Tree 数据
  竞争自由仍未证明。
- `pcd_save.interval=-1`、路径历史和运行计时记录的长期内存策略不在三期
  实现范围，D3-7 已确认三期只记录风险，不改变兼容语义。
- 新拉取的第三方 `livox_ros_driver` 默认 `all` 目标与当前系统头/C++ 标准
  不兼容；本期只验证其消息生成及 FAST_LIO 自身全部节点/测试目标，不修改
  第三方源码。
- 三期没有未关闭的 blocking/major/minor finding；进入下一阶段前应建立
  新任务书并重新确认范围，不在本阶段顺手扩展。
- 最终里程碑只在本地建立，未推送、未建 PR、未发布或部署。
