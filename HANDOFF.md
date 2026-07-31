# HANDOFF

## 当前阶段

第四期“稳定公开核心 API 与异步核心运行时”已经完成生产实现、统一验证、
V13a/V13b 审查、集中式文档和归档。实现检查点为
`02b55925a916c4fa01642702cfa9297003632bb2`，完整任务与验收证据见
[四期重构任务](重构文档/重构执行文档/归档/四期重构任务.md)。

## 最近交付与验证

- 新增安装公开目标 `fast_lio::core` 和 `FastLioCore` API，公开输入固定为
  Mid-360 原生 specific force `g`、角速度 `rad/s`；内部 IKFoM、
  ikd-Tree、`MappingEngine` 和测试接缝不进入安装面。
- 一个核心工作线程负责会话输入、估计与回调；连续性破坏创建冷启动新
  会话，算法/地图/不变量故障保持终止。结果池严格为 `Q+2`，默认
  `Q=4`，租约 move-only，点云按输出掩码物化。
- 实现检查点的全新 clone Release 构建和 12/12 CTest 通过，其中包含
  tests-on/tests-off 安装、源码树外 consumer、动态链接和公开符号闭包；
  同步参考连续 3 次一致，全部 fixture SHA 清单通过。
- 严格 ASan/LSan/UBSan 11/11 通过；三条 Helgrind 定向用例均为
  `0 errors`，确定性并发压力通过。宿主 TSan 不可用，因此数据竞争自由
  尚未由 TSan 证明。
- ROS 1 Release 回归精确 8 项 xUnit 全部通过，接口保持 32 参数、8 topic，
  摘要 `536b0d4958ef`；ROS 1 仍同步调用内部 `MappingEngine`。
- 真实 Mid-360 录包以 1.0× 输入公开异步核心：871/871 状态轨迹匹配，
  状态误差为 0；无会话中断、终止 fault、输入/池/调用方丢弃或持续积压。
  P50/P95/P99/max 为 `3.52/4.36/5.15/6.43 ms`，回放最大滞后
  `0.407 ms`，峰值 RSS `130196 KiB`。
- V13a 完整实现 diff 审查为 0 blocking、0 major；两个用户 patch 指纹
  未变，`mid360/` 仍未跟踪且未进入提交。
- V13b 最终候选审查为 0 blocking、0 major；第四期任务书已唯一归档，
  最终 Git 里程碑由主题
  `milestone(phase4): stabilize public asynchronous core` 定位。

## 风险与下一步

- 下一阶段开始前先依据已归档边界确认 Phase 5/ROS 2 的实际目标；不要把
  第四期同步 ROS 1 回归入口误写为已迁移到异步核心。
- ROS 2、Phase 5、72 小时运行和跨场景定量精度尚未实现或证明；单个无
  真值录包只能作为补充运行证据。
- TSan 仍因宿主运行时不可用；Helgrind 与定向压力通过不能外推成完整的
  数据竞争自由证明。
- 地图、Path/PCD/timing 历史和部分 ikd-Tree 状态的长期上界仍是未完成
  的项目级需求；结果池有界不等于完整运行期内存有界。
- `AGENTS.md`、`重构已完成内容总结.md` 的阶段前用户修改及未跟踪
  `mid360/` 必须继续保护，不进入第四期里程碑。
