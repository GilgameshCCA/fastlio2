# HANDOFF

## 当前阶段

一期完整交付由 annotated tag `phase1-final` 标识。二期采用“输入与 IMU
前端核心化”，任务 0.1 至 0.3 已完成：起点和工作区已保护，修改前基线全绿，
D2-1、D2-2、D2-3、D2-9 已由用户确认并由
`docs(phase2): finalize input and IMU frontend plan` 固定。二期生产代码尚未开始。

## 最近交付

- 固定 `phase2_start_head=30bb2fc16b3a0c13863c35e561ddcaaa32b67a84`，
  记录并保护开始执行前已有的修改和未跟踪任务书。
- 确认仓库及项目目录没有真实 Mid-360 记录；容量依据只使用设备标称
  200000 点/秒、典型 10 Hz、IMU 最高 500 Hz 和保守 2 秒窗口。
- 前端核心默认上限确认为：队列加 pending 合计 20 帧、单帧 80000 点、
  总计 400000 点、IMU 1000 条；不新增 ROS 参数。
- pending 不可丢弃；LiDAR 满载时优先淘汰最旧未处理完整帧，单帧超限拒绝；
  IMU 队列允许达到 1000 条，第 1001 条合法样本到达时触发 F，并作为新
  epoch 首样本。
- 确认删除只创建空文件的 `imu.txt`；上述参数和语义必须同步写入后续核心
  契约、API 和使用文档。

## 验证结果

- 修改前 Release 纯核心 CTest 1/1 通过。
- 修改前 ROS/catkin 生成 4 份 xUnit，4 项测试、0 错误、0 失败。
- 一期 `mid360_preprocessor_test` 在 Debug 配置下直接执行，ASan、LSan、
  UBSan 均无报告，10000 帧容量测试通过。
- 工具链为 Ubuntu 22.04.5、GCC 11.4、CMake/CTest 3.22.1、Eigen 3.4、
  PCL 1.12.1、catkin 0.8.10、roscpp 1.15.14 和 Valgrind 3.18.1。
- 当前无 Clang，MSan 不可用；任务 1.2 必须执行 Valgrind 和逐字段赋值支配
  审计，不得用 ASan/UBSan 代替未初始化读取检查。

## 当前风险

- 尚无真实 Mid-360 数据；当前结论不覆盖真实定位精度或完整端到端等价。
- D2-4、D2-5、D2-7、D2-8 仍待旧实现字符化，D2-6 仍待未初始化读取审计；
  未闭环前不得生成稳定 expected 或迁移生产模块。
- ROS 基线依赖临时 Livox ROS 1 overlay；MSan 当前不可用。
- ROS 1 仍是临时回归入口；ROS 2、完整核心、后台处理、地图重构及完整
  估计器 epoch 管理不属于当前已实现能力。

## 下一步

执行任务 1.1：在旧实现上字符化固定偏移、自同步、扫描结束、等时 IMU、
重复点偏移和 ROS 1 接口，再请用户确认 D2-4、D2-5、D2-7、D2-8。
