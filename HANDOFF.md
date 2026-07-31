# HANDOFF

## 当前阶段

第四期匿名审查整改已经完成生产修复、统一验证、正式复审、集中式文档和
归档。整改实现检查点为
`387125f7be58a3649f0c5735e1164e262e8a69e8`；完整判断、复现、验证和
findings 见
[四期匿名审查整改任务](重构文档/重构执行文档/归档/四期匿名审查整改任务.md)，
原第四期历史见[已归档四期重构任务](重构文档/重构执行文档/归档/四期重构任务.md)。

## 最近交付与验证

- 匿名报告的 blocking 成立：mapping 已返回 fault 且输入线程同时挂起
  session transition 时，旧仲裁会跳过终止锁存。确定性回归在旧逻辑上
  稳定观察到 fault 被 session 2 掩盖。
- 完成仲裁已最小调整为 stop/cancel→mapping fault→pending transition；
  同一测试现保持 session 1、锁存原 `kInvalidInput` 并恰好投递一次终止
  事件。未扩大锁区或改变停止、正常结果和回调线程契约。
- `fast_lio_phase4_reference_test` 已接入常规 CTest：日常重放 1 次，
  独立验收仍重放 3 次。解释器显式要求 Python ≥3.6，脚本已移除隐式
  Python 3.9/3.7 依赖。
- `StartResult.lifecycle` 现明确表示启动线性化点提交值；回调或 stop 可在
  `start()` 返回前推进实时状态，调用方应以 `state()` 查询当前快照。
- 无 ROS Release 13/13 CTest、严格 ASan/LSan/UBSan 12/12、独立同步参考
  3 次、4 组 fixture SHA 和 tests-on/tests-off 安装 consumer 全部通过。
- ROS 1 固定 8 项 xUnit 全部通过，接口仍为 32 参数、8 topic，摘要
  `536b0d4958ef`。正式实现审查修复 Python 兼容性 major 后为
  0 blocking、0 major。
- 最终候选审查修正两处文档时态 minor 后为 0 blocking、0 major；整改
  任务书已唯一归档，补充里程碑由主题
  `milestone(phase4-review-fix): close anonymous review findings` 定位。
- 两份用户 patch 指纹未变，未跟踪 `mid360/` 没有进入整改提交。

## 风险与下一步

- 下一阶段开始前先依据原第四期与本次整改的合并边界确认 Phase 5/ROS 2
  实际目标；不要把 ROS 1 同步回归入口误写为已经迁移到异步核心。
- 原第四期 `d6de852` 保留为历史里程碑，但匿名 blocking 已证明其不能
  单独代表当前最终验收；必须与本次整改补充里程碑共同定位交付。
- ROS 2、Phase 5、72 小时运行和跨场景定量精度尚未实现或证明；单个无
  真值录包只能作为补充运行证据。
- TSan 仍因宿主运行时不可用；Helgrind 与定向压力通过不能外推成完整的
  数据竞争自由证明。
- 地图、Path/PCD/timing 历史和部分 ikd-Tree 状态的长期上界仍是未完成
  的项目级需求；结果池有界不等于完整运行期内存有界。
- `AGENTS.md`、`重构已完成内容总结.md` 的阶段前用户修改及未跟踪
  `mid360/` 必须继续保护，不进入整改里程碑。
