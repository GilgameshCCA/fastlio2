# HANDOFF

## 当前阶段

一期实现、复审修复、验证和文档归档均已完成。最后一个代码提交为
`3ad1f98027316fd3a5b05f2bff11351b799d404e`；完整一期交付以 annotated tag
`phase1-final` 为唯一最终 Git 里程碑。原提交
`0b54e9061e1f7672e6bacab52547b99bbb64e5d9` 仅保留为首次归档历史检查点。

## 最近交付

- 保持一期欧氏距离和特征分类语义，补齐 Previous/Next edge、小平面、零范数和扫描线容量回归测试。
- 修复点云时间回退时的队列配对，捕获非法预处理参数，并补齐 Release、OpenMP、PIC、安装和依赖闭包。
- 提取 `src/ros1/runtime_paths.*`，默认将 PCD 和运行日志写入 `$ROS_HOME/fast_lio`，不再依赖编译时源码目录。
- 将 4 个 ROS/catkin 测试接入 xUnit；纯核心安装支持 `find_package(fast_lio CONFIG)` 和 `fast_lio::core_preprocess`。
- 完成四轮复审修复后的集中式文档同步，并以 `phase1-final` 标识最终交付。

## 验证结果

- 14 项 fixture SHA-256 通过；原始 4 项相对基线
  `5a10f0d4e91aecabb1f37f171eddbb9f6220ce69` 未变化。
- Release 核心 CTest 1/1、ASan/UBSan/LSan CTest 1/1 均通过；距离平方反向突变会被 3 项阈值测试拒绝。
- ROS/catkin CTest 4/4 通过，`catkin_make run_tests` 生成 4 项 xUnit，0 错误、0 失败。
- 纯核心安装、CMake Config 消费和静态库 PIC 验证通过；关闭测试的 catkin 安装为 0 项测试。
- 隐藏构建源码后，安装节点仍能启动并创建运行输出；动态依赖和 `git diff --check` 通过。

## 当前风险

- 尚无真实 Mid-360 数据；当前结论只覆盖模块、构建和无输入启停，不覆盖真实场景定位精度或端到端算法等价。
- ROS 1 仅是临时回归入口；ROS 2、完整核心库、IMU/同步解耦及后台处理不属于一期交付。

## 下一步

一期没有已知未收尾事项。开始二期实现前，先审查并确认尚未纳入版本控制的
`重构文档/重构执行文档/二期重构任务.md`；不得把一期明确排除的能力写成既有实现。
