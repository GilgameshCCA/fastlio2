# HANDOFF

## 当前阶段

第五期任务 0 的起点保护、全量基线、ROS 2 工具链字符化和完整 D5 冻结
已经完成，生产代码尚未开始。用户于 2026-07-31 选择
“ROS 2 薄适配层最小完整纵向闭环”方案：独立 ament 包消费已安装
`fast_lio::core`，第五期保留 ROS 1 回归入口，并以有界 Path/PCD/timing
策略优先满足长期内存目标。范围、权衡、门禁和任务见
[五期重构任务](重构文档/重构执行文档/五期重构任务.md)。

2026-08-01 已完成第五期任务书五轮匿名审查整改：首轮关闭 1 项 blocking
级规划矛盾和 7 项 major，第二轮关闭 4 项 major 和 4 项 minor，第三轮关闭
结果消费故障边界 major 和 DDS 证据口径 minor，第四轮补齐非结果消费来源、
DDS event callback、失败 sink 外部副作用和审查轮次口径，第五轮固定无序诊断
调度、终止原因保留、空消费水位和 context 关闭线性化。用户于 2026-08-01
明确要求按任务书连续开始实施；0.4 正在建立
`docs(phase5): freeze ROS 2 adapter vertical-slice plan` 检查点，之后剩余
29 项任务从 1.1 继续。

最近完成的生产交付仍是第四期匿名审查整改，整改实现检查点为
`387125f7be58a3649f0c5735e1164e262e8a69e8`；完整判断、复现、验证和
findings 见[四期匿名审查整改任务](重构文档/重构执行文档/归档/四期匿名审查整改任务.md)，
原第四期历史见[已归档四期重构任务](重构文档/重构执行文档/归档/四期重构任务.md)。

## 最近交付与验证

- 第五期任务 0 使用仓库外 RoboStack Humble/rclcpp 16.0.19 环境实际构建
  官方 livox_ros_driver2 1.2.6 和 Livox-SDK2 v1.3.1；CycloneDDS 1.3.4 为主
  RMW，Fast DDS 6.2.10 完成交叉字符化。
- 第五期本次基线重新通过无 ROS Release 13/13、严格 Sanitizer 12/12、同步
  参考 3 次、tests-on/off 安装 consumer、ROS 1 精确 8 项及摘要
  `536b0d4958ef`；真实录包 874/17479 输入和第四期轨迹参考保持一致。
- 已冻结事件 FIFO=8、关闭最多 15 个工作单元、Path=1000 pose、PCD 默认
  50/最多 100 帧与 1000000 点、32 项 identity 参数和逐 topic QoS。双 RMW
  强制慢订阅只有 end-to-end gap，未触发可归因 message-lost，因此两个输入
  DDS loss 均为 `unknown` 且本期不安装 DDS event callback。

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

- 下一步按任务 1.1 冻结 ROS 1→ROS 2 迁移清单，再建立 expected/SHA 和
  前置红测；不得越过 1.4 检查点直接写生产 ROS 2 node。
- 可重复 ROS 2 工具链当前位于仓库外可删除环境，只证明 Ubuntu 22.04 上的
  Humble/CycloneDDS 主路径和 Fast DDS 补充路径；不能外推到其他发行版。
- 第五期继续保留 ROS 1 同步入口作为冻结回归判据；只有后续独立阶段在
  ROS 2 完整验收后才能讨论退役，不得在第五期提前删除。
- 原第四期 `d6de852` 保留为历史里程碑，但匿名 blocking 已证明其不能
  单独代表当前最终验收；必须与本次整改补充里程碑共同定位交付。
- ROS 2、Phase 5、72 小时运行和跨场景定量精度尚未实现或证明；单个无
  真值录包只能作为补充运行证据。
- TSan 仍因宿主运行时不可用；Helgrind 与定向压力通过不能外推成完整的
  数据竞争自由证明。
- 五期只关闭 ROS 2 适配层拥有的 Path/PCD/timing 历史上界；地图和部分
  ikd-Tree 状态的长期上界仍是后续项目级需求。即使五期通过，也不能宣称
  完整进程内存已经有界。
- 单输出线程只承诺停止时 drain 元素数有界，不承诺不可取消的 DDS/文件
  调用具有硬墙钟上限；若需要该保证，必须另行设计可取消或隔离 I/O。
- Q=4 丢旧会使相应帧一致缺失于 ROS、TF、Path、PCD 和 timing；Path
  十帧门禁、PCD interval、timing 和运行统计只按保留结果推进。有限 PCD
  分段与流式日志只约束内存，累计文件数量和磁盘占用仍可能增长。
- 消费结果、控制事件、生产侧故障、无序诊断或生命周期动作时若 sink 失败，
  必须按有序源序号或关闭锁区冻结的消费水位截断，不再启动更晚正常输出；
  已进入失败 sink 的调用可能留下不可回滚外部副作用，须与完整 sink 成功分记。
- 输出循环只要存在有序候选就先消费当前最小序号；完成非终止有序来源后
  重新检查，仍无有序候选才最多消费一次合并诊断。终止来源后只把 pending
  诊断并入快照，不再调用日志 sink；无序故障释放的已接受 fault 必须保因。
- node 主动关闭必须先置单调 latch 再触发 context shutdown；外部 context
  失效统一作为外部生命周期取消，不依赖 shutdown callback 的到达先后。
  只有 context 仍有效时的 publish 异常才是 publish consumer fault；最终文件
  flush 失败仍是故障。尚无完整有序项时消费水位明确为 `none`。
- DDS loss 在当前两个输入上已固定为 `unknown`，本期不安装 DDS event
  callback；end-to-end delivery gap 只能独立记录，不能归因为 DDS 丢失。
- `AGENTS.md`、`重构已完成内容总结.md` 的阶段前用户修改及未跟踪
  `mid360/` 必须继续保护，不进入整改里程碑。
