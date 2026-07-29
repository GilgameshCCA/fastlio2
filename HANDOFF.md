# HANDOFF

## 当前阶段

一期交付由 annotated tag `phase1-final` 标识。二期采用“输入与 IMU 前端
核心化”，实现、验证、文档、归档和最终阶段审查均已完成；正常旧实现参考由 commit
`abf3b033657396355f5867a4a0f7e546f84fbc9b` 唯一定位。纯核心输入、
前端 epoch/容量，以及 ROS-free IMU 初始化、预测、去畸变、故障原子性和
长期容量边界均已锁定；生产 ROS 1 节点已只使用新前端和 IMU 处理器，
最终 ROS 1 接口 guard 和确定性前端组合路径已接入固定 8 项 xUnit；
V1 至 V6 统一验证矩阵、完整生产/构建/测试 diff 审查和最终阶段审查均已
通过。实现检查点为 `72ceb58dcac418a05b5a54cb1a03d4bb006f5e77`；
二期任务文档已唯一归档。最终交付由主题为
`milestone(phase2): complete input and IMU frontend refactor` 的当前
里程碑 commit 唯一定位。

## 最近交付

- 任务 7.4 已审查从固定 `phase2_start_head` 起算的最终净 patch、无遗漏的
  工作树状态、3 个正序 commit 完整 patch 和任务 1.5 baseline 完整 patch；
  patch 正文均与 Git 对象一致，最终净 patch 在固定起点 detached worktree
  通过应用检查。修复归档后一期相对链接和最终态文档表述后，复审为
  0 blocking、0 major、0 minor。
- 任务 7.5 在最终里程碑 commit 中原子完成 7.4/7.5 两处状态；该 commit
  不包含用户 `AGENTS.md`，且未推送、未建 PR、未发布或部署。
- 任务 7.3 已将二期任务文档唯一移动到
  `重构文档/重构执行文档/归档/二期重构任务.md`，并修复 README、
  功能索引、项目结构和其他文档中的旧路径及相对链接；执行文档根目录不再
  保留重复副本。
- 任务 7.1 复跑核心 `3/3` 和 ROS/catkin xUnit `8/8` 后，创建
  `refactor(phase2): extract input and IMU frontend core`，commit 为
  `72ceb58dcac418a05b5a54cb1a03d4bb006f5e77`。该实现检查点只包含
  102 个已审查生产、构建和测试路径，不包含集中式文档或用户
  `AGENTS.md`，也不代表阶段已归档。
- 任务 6.2 从任务 1.5 基线逐项展开 40 个已跟踪生产/构建/测试/删除路径
  和 62 个未跟踪交付文件，并结合 V1 至 V6 结果完成复审。发现并修复
  `ImuProcessorInitializationTestAccess` 缺少测试构建宏门禁的问题；
  对应 ROS 组合测试目标显式启用该测试宏，生产侧包含探针按预期拒绝。
- 任务 6.1 在全新目录完成 V1 至 V6：detached 参考基线三次生成、当前
  纯核心 Release/Debug、安装 consumer、ROS 1、内存工具、一期最终 tag
  回归及受保护源码/范围搜索均已复验。
- 仓库外 consumer 经安装 package target 调用 `SensorFrontend` 四个运行
  方法并退出 0；无输入 ROS 节点持续运行 5 秒无 ERROR/FATAL，SIGINT 后
  203 ms 正常退出。
- 任务 5.4 已逐项审查 `laserMapping.cpp`、共享头、IKFoM 接缝、构建配置
  和全部新增生产模块。地图、点面匹配、发布坐标变换、IKFoM 状态/雅可比/
  噪声公式及其阈值没有语义差异；生产 diff 均可追溯到二期已确认任务。
- 共享核心 depfile、archive 符号和源码范围没有 ROS、Livox、运行路径、
  `Pose6D`、`common_lib.h` 或直接 Boost filesystem/system 污染。安装面
  仍只有两个公开 archive、四个公开头和四个 CMake package 文件。
- `ros1_frontend_pipeline_test` 现直接使用生产参数映射和 Livox/IMU 两层
  适配器，驱动真实 `SensorFrontend`、固定初态 IKFoM/`ImuProcessor`
  及生产 epoch 协调函数；测试支持与场景断言分文件，未增加第 9 个 xUnit。
- 组合路径验证首组跳过、十个无传播时间的初始化结果、空点云成功传播早于
  模拟下游提前分支、非法完成证明、启动期自同步 F、同轮 `X > F`、运行期
  拒绝/淘汰/容量/回退/间隔/自同步 X，以及组移出后的真实处理器 fault。
- 生产路径仍只有新前端、协调器和 `ImuProcessor`；旧输入/同步/IMU 实现
  已删除，受保护时间差警告、初始化日志和 timing CSV 数据链保持不变。
- 最终接口 guard 保持 canonical manifest 与 SHA 清单字节不变，显式处理
  D2-4、D2-9 和任务 2.2 安装面，并精确锁定 `/path` 全局 header/历史、
  Odometry 默认字段、两路点云转换/类型以及两种 binary PCD 写入；它已
  聚合进既有 `runtime_paths_test` xUnit，仍不增加第 9 个测试入口。
- 四项 `SensorFrontendConfig` 默认容量明确保持为：队列加 pending 合计
  `20` 帧、单帧 `80000` source points、队列加 pending 合计 `400000`
  source points、队列 `1000` 条 IMU，均为 inclusive。这些值不新增 ROS
  参数，也不是设备/消息硬上限；相邻 raw IMU 最大合法间隔仍是不可配置的
  inclusive `0.020001 s`。

## 验证结果

- 最终审查覆盖 99 个净交付路径；当前交付无未跟踪文件，范围外只剩用户
  `AGENTS.md` 的未暂存修改。3 个正序 commit patch、单独 baseline patch
  和最终净 patch 均完成正文一致性/可应用性检查；本地 Markdown 文件与
  二期日志锚点全部有效。
- 任务 7.1 提交前再次通过无 ROS Release CTest `3/3` 和 ROS/catkin
  8 tests、0 errors、0 failures、0 skipped；实现暂存区
  `git diff --cached --check` 通过，集中式文档、README 和用户
  `AGENTS.md` 均未进入实现 commit。
- 任务 6.2 修复后，无 ROS Release CTest 为 `3/3`；ROS/catkin xUnit
  为 8 tests、0 errors、0 failures、0 skipped；接口 guard 仍为 32 个
  参数、8 个 topic、canonical 摘要 `536b0d4958ef`。完整复审为
  0 blocking、0 major、0 minor，`git diff --check`、脚本语法、删除项
  残留引用、测试头安装泄漏、暂存区和用户 `AGENTS.md` 指纹均通过。
- 无 ROS Release CTest 精确 `3/3` 通过；三个核心二进制通过严格
  ASan/LSan/UBSan，完整核心目标通过
  `-Wall -Wextra -Wpedantic -Werror`。
- Valgrind 3.18.1 报告 0 error，definite/indirect/possible leak 均为 0；
  仅 `libgomp` 初始化拥有 8 字节 still-reachable 全局块。当前无 Clang，
  MSan 为 N/A；逐字段赋值支配人工审计已完成。
- ROS/catkin Release 全构建、7 个 C++ 测试和节点脚本直接执行均通过；
  xUnit 精确 8 份，每份 `tests=1`，0 错误、0 失败、0 跳过。
- `phase1-final` detached worktree 的纯核心 CTest `1/1`、ROS/catkin
  xUnit `4/4` 均通过；worktree 保持 clean。
- 新组合目标直接连续运行三次通过；本次修改的组合场景、测试支持和入口三个
  翻译单元均以 `-Wall -Wextra -Wpedantic -Werror` 编译通过，其中既有
  生产/第三方头按系统头边界处理。
- 接口 guard 正向验证为 32 个参数、8 个 topic、canonical 摘要
  `536b0d4958ef`；原 14 项与门禁复核新增 24 项源码接口 mutation 共
  38/38 全部按预期被拒绝。复核发现的 `/path`、Odometry、PCD、点云
  payload、ROS API 枚举、死定义遮蔽和旧 counter 宽松归一问题均已闭环；
  最终自查为 0 blocking、0 major。
- 任务 5.4 复验无 ROS Release CTest 为 `3/3`，运行路径与最终接口 guard
  通过；`git diff --check`、未跟踪源码尾随空白、依赖与排除项搜索均通过。
  本项完整生产 diff 终审为 0 blocking、0 major、0 minor。
- `BUILD_TESTING=ON/OFF` 两套无 ROS 安装树逐文件一致，均恰好包含 4 个
  公开核心头、2 个生产 archive 和 4 个 CMake package 文件；内部 IMU
  目标、头和测试观察器均未安装或导出。
- detached 1.5 基线的 legacy runner 三次只读验证通过，worktree 保持
  clean；当前 fixture 与基线逐文件一致并通过 19/19 SHA-256。IMU depfile
  和 archive 符号无 ROS、Livox、`Pose6D`、`common_lib.h` 或直接 Boost
  filesystem/system 污染。
- 用户维护的 `AGENTS.md` 未被暂存或改写。

## 当前风险

- 尚无真实 Mid-360 数据；现有证据不覆盖真实定位精度或完整端到端等价。
- 当前接口 guard 是刻意严格的源码/构建门禁，不是 C++ 编译器 AST，也不
  证明运行期数值或端到端等价；受保护源码的格式或结构变化需同步审查门禁。
- 对整个依赖图全局追加严格告警会被既有 vendored IKFoM 头中的多余分号和
  未使用参数阻断；本项只对新增/修改测试翻译单元执行严格告警，不据此宣称
  第三方头零告警。
- ROS 基线依赖临时 Livox ROS 1 overlay；当前无 Clang，MSan 不可用。

## 下一步

二期没有未完成任务。当前里程碑未推送、未建 PR、未发布或部署；开始后续
阶段前，应先创建新的阶段任务文档并重新记录工作区起点与范围外修改。
