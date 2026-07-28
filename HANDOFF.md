# HANDOFF

## 当前阶段

一期完整交付由 annotated tag `phase1-final` 标识。二期采用“输入与 IMU
前端核心化”，任务 0.1 至 1.4 已完成，参考基线的最终完整 diff 复审已
闭环。D2-1 至 D2-9 已全部确认；旧同步、IMU 行为、ROS 1 接口和正常等价
数值参考均已冻结，生产架构迁移尚未开始。下一项是任务 1.5 基线 commit
及提交后的临时生成工具清理。

## 最近交付

- `test/data/sensor_frontend/case_manifest.json` 固定 2 个
  `legacy_equivalence` 和 18 个 `d2_contract_only` case。两组正常旧实现
  输入分别覆盖静止初始化，以及非零运动、非单位外参、点顺序和完整 PCL
  元数据/normal 保留；D2-only case 精确覆盖 D2-1 至 D2-9。
- 每个 legacy case 生成 7 份固定 schema CSV；输入为每帧显式记录真实
  预处理后应保留的有序 raw point index。C++ runner 对真实预处理得到的
  group、queue 和 pending 点云逐点核对，Python 验证器从事件流独立推导
  ready、分组 IMU、剩余队列和 pending，并精确核对点云默认/覆盖元数据。
  CSV 还记录 ready-only 组 epoch、完整 IKFoM `x/P` 和前端状态。
  `SHA256SUMS` 恰好保护 manifest、接口 manifest、2 个输入、14 个 legacy
  expected 和 1 个 D2 expected，共 19 项。
- 生成器以源码、mode 和完整稳定化 patch SHA guard 限制旧 oracle，连续
  运行 3 次逐字节比较，并严格隔离 legacy 与 D2-only。输出验证器会拒绝
  缩点、替换已保留点、默认/空输出元数据联动伪造、额外 cloud key、分组
  IMU 与剩余队列重叠、pending/选择状态抹除，以及初态、连续性或 epoch
  破坏。
- 字符化 harness 与参考 runtime 已拆为独立公开测试模块；唯一私有 bridge
  翻译单元负责旧 `laserMapping.cpp`、`Measures`、`ImuProcess` 和 IKFoM，
  不暴露可变全局，也不进入生产接口或安装面。

## 验证结果

- Release 生成连续 3 次逐字节一致；canonical 比较和 19/19 SHA-256
  通过，`SHA256SUMS` 自身摘要为
  `452c1354b98f710ead5efa6f3e9a8b12618ffefc41b52aa619137382a884eebf`。
  Valgrind 3.18.1 对旧 IMU 审计和两组完整 fixture 均无报告。
- Debug runner 在
  `ASAN_OPTIONS=detect_leaks=1:halt_on_error=1:abort_on_error=1:strict_string_checks=1`、
  `LSAN_OPTIONS=exitcode=87:report_objects=1` 和
  `UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1` 下通过 3 次生成及
  canonical 比较，无 ASan、LSan 或 UBSan 报告。
- ROS/catkin CTest 5/5；xUnit 恰好 5 份，汇总
  tests=5、errors=0、failures=0、skipped=0。Release 纯核心 CTest 1/1。
  ROS 1 接口 guard 仍为 32 个参数、8 个 topic、摘要 `536b0d4958ef`。
- 受保护生产路径除 `src/IMU_Processing.hpp` 已锁定的 5 行稳定化外无
  tracked/untracked 变化；源码、patch 和 mode 指纹保持一致。初审问题及
  终审发现的输入点身份、全局 cloud key、IMU/queue/pending 独立推导问题
  均已修复；最终对抗复审进一步闭合了 frontend 行型污染、未调用处理器时
  伪造 EKF `X/P` 变化和 processor output 换序。最终三路完整复审均为
  0 blocking、0 major、0 minor。

## 当前风险

- 尚无真实 Mid-360 数据；当前结论不覆盖真实定位精度或完整端到端等价。
- `0.020001 s` 只由官方 50 Hz 标称周期和浮点表示裕量支持，没有真实设备
  抖动记录；不得表述为实测阈值。
- ROS 基线依赖临时 Livox ROS 1 overlay；当前无 Clang，MSan 不可用，
  未初始化读取证据由 Valgrind 和逐字段赋值支配审计提供。
- CSV 中的 epoch 是由 manifest 初态驱动的测试协调器字段；旧生产全局没有
  epoch，不能把该列误述为旧实现原生状态。
- 旧类的 `-1.0` 锚点哨兵，以及空 IMU、零均值、非有限输入和无有效区间
  行为都不得迁移；新实现按 D2-6 使用显式有效性和 `fault`。
- 当前生成器/验证器、runner、字符化与 IMU 审计、旧 harness/runtime、
  私有 bridge 和三个 legacy wrapper 都是任务 1.5 baseline commit 前的
  临时工具。必须先由 commit 完整保存，再连同三个临时 CMake 目标和 aggregate
  xUnit 入口从当前工作树删除；后续 V1 只在 detached worktree 中恢复运行。
  固定 fixture、通用 xUnit/CMake helper、5 行旧 IMU 稳定化和独立 ROS 1
  接口 guard 保留，接口 guard 暂时脱离 xUnit，任务 5.2 再适配接回。
- 不存在生产 C 入口；处理开始后的 epoch 中断按已确认策略进入 X，需要
  重启或外部恢复，不能宣称自动连续恢复。
- ROS 1 仍是临时回归入口；ROS 2、完整核心、后台处理、地图重构及完整
  估计器 epoch 管理不属于当前已实现能力。

## 下一步

执行任务 1.5：重验范围与 SHA-256，创建
`test(phase2): freeze input and IMU frontend baseline`，记录 commit，
再按任务书精确清单删除临时程序、三个目标、aggregate xUnit 入口和 wrapper，
同时保留固定数据与后续回归基础。
