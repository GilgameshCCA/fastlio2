# HANDOFF

## 当前阶段

第三期匿名审查二次整改已完成。实现检查点为
`2e48270854187abe219ecf545574f1722acbd234`；完整交付由主题为
`milestone(phase3-review-fix): close second review findings` 的里程碑
commit 唯一定位。第二轮复审判断、选择和执行证据见
[已归档二次整改任务](重构文档/重构执行文档/归档/三期匿名审查二次整改任务.md)；
第一轮整改和原第三期任务继续作为历史记录保留。最终外部复审以
`8.7/10` 接受该里程碑，结论为 0 blocking、0 major，无需继续代码整改。
2026-07-30 又以用户提供的 Mid-360 ROS 2 录包完成独立真实数据验收；
正式回放在 `12:06:14–12:07:47 +08:00` 执行，晚于三期最终复审接受记录
`3eff198` 的 `11:52:38 +08:00`。该验收不改变三期实现检查点或历史里程碑，
归档交付由主题为
`milestone(mid360-validation): archive first real-bag acceptance` 的
commit 唯一定位，证据边界见
[已归档 Mid-360 真实录包验证](重构文档/重构执行文档/归档/Mid-360真实录包验证.md)。

## 最近交付与验证

- tests-on 现在同时构建无测试宏的 production mapping archive 和隔离的
  testable archive；只有 `mapping_engine_test` 链接 testable 版本。ROS
  节点、适配库和组合测试统一使用 production 类型定义，关闭了复审指出的
  `MappingEngine`/`ScanToMap` ODR 风险。
- 既有控制台 `ave ICP` 已恢复为下采样结束至地图提交开始的 legacy
  pre-map 区间；measurement-update 只保留为内部细分指标。D3-5 的
  “地图提交成功后才发布正常输出”契约保持不变。
- 全新 `git clone --no-local --recurse-submodules` 的实现检查点 Release
  构建和 `4/4` CTest、严格 ASan/LSan/UBSan `4/4`、tests-off archive
  符号扫描、ROS/catkin `8/8` xUnit、36-case fixture/7 文件哈希、
  7 regions/8 state groups 字符化、32 参数/8 topic 接口 guard 和
  `git diff --check` 全部通过。
- 最终复审独立确认 production/testable 链接与符号边界、legacy pre-map
  计时和 D3-5 差异记录均已闭环，并接受 `bcbaa24` 为有效最终里程碑。
- 真实录包覆盖约 `87.54 s`、874 帧 LiDAR、17479 帧 IMU 和
  17453856 个原始点；数据完整性、点数、时间单调性和有限性检查通过。
  保持原 `mid360.yaml` 的等速端到端回放完成 870 帧正常 mapping 和
  870 条 Odometry，无算法错误、丢帧、回退或空扫描告警。
- 870 个正常输出帧的总处理耗时中位数 `3.59 ms`、P99 `5.00 ms`、
  最大 `5.24 ms`，均低于约 `100 ms` 的 LiDAR 周期；峰值 RSS
  `379116 KiB`。保存的 PCD 含 2619100 个有限点，定性审查未见地图发散
  或整体坍塌。

## 风险与下一步

- “没有真实 Mid-360 录包”的运行证据缺口已经关闭，但当前只有一个约
  87 秒样本。没有独立真值，不能宣称定量定位精度；估计轨迹长
  `74.38 m`、起终点相距 `1.697 m`，只有确认实采路线物理闭环后才能把
  后者解释为闭环残差。72 小时稳定性和多场景积压行为仍未验证。
- 当前宿主 TSan 运行时不可用，ikd-Tree 数据竞争自由未证明。
- `pcd_save.interval=-1`、Path/PCD 缓冲和部分 ikd-Tree 状态仍无通用长期
  上界；本次按已确认兼容边界未改变默认策略。
- 两份用户维护的未暂存 patch 保持原指纹且未进入任何整改提交；后续工作
  继续避免覆盖它们。
