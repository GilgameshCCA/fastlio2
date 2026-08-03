# HANDOFF

## 当前阶段

第七期“ROS 1 退役与最终构建收口”已经完成生产实现、最小自动验收和完整
Agent diff 审查。实现检查点为
`8ed7fdcf06d72ed8a3601b7f4396891d72e35eac`，主题为
`refactor(phase7): retire ROS 1 build surface`。集中式文档和执行日志已经
完成，任务书已唯一归档；最终完整交付由主题为
`milestone(phase7): archive ROS 1 retirement` 的本地 Git 里程碑定位。

第六期完成后的未审查交接由空提交
`ff31e3f8b101938fa0606d4d9653c16c0b2694b1` 标记。CCA 尚未对第六期或
第七期完整 diff 进行人工审查或确认接受；该状态与实现、自动验收和 Agent
审查完成状态分开报告。

## 最近交付与验证

- 根 `CMakeLists.txt` 已收口为唯一的纯 C++17 核心构建；ROS 1 option、
  catkin、节点、消息、根资源和专属测试已删除。ROS 2 继续作为独立 ament
  consumer，只链接仓库外安装的 `fast_lio::core`。
- 第五期迁移参考改从冻结提交
  `c473567526391f4e67fc33dad5c642d36da715dc` 读取 ROS 1 旧源；当前工作树
  无需保留旧源码。V7-1 退役边界和迁移证据/当前 ROS 2 生产存在性均通过。
- 在同一 RoboStack Humble/GCC 14/PCL 1.15 环境中完成全新 Release 核心
  全量编译、安装和 ROS 2 构建。核心 API、tests-on/tests-off 安装 consumer
  和数值集成 3/3 通过；Mid-360/IMU 输入适配、安装后生产图、资源及包边界
  4/4 通过。
- 首次无上限并行编译在 15 GiB、16 线程、无 swap 宿主上触发全局 OOM；
  后续固定 `CMAKE_BUILD_PARALLEL_LEVEL=2` 和 `--parallel 2` 后稳定完成。
  主机 PCL 1.12 核心与 RoboStack PCL 1.15 consumer 的 ABI 冲突通过统一
  V7-2/V7-3 工具链解决；包边界验证器同时修复了对 CMakeCache 类型的误判。
- 七期候选完整审查为 0 blocking、0 major。核心和 ROS 2 生产冻结区没有
  行为改动；实现提交未包含阶段前 `AGENTS.md`、完成内容总结或 `mid360/`。

## 风险与下一步

- 七期按用户要求只保留 3 项核心、4 项 ROS 2、静态边界和完整 diff 审查；
  未重跑 Sanitizer、长期、重复、Fast DDS 或真实录包。第五、六期已通过的
  双 RMW、真实录包和内存证据继续作为历史事实，不能写成七期新结果。
- 真实录包没有独立真值；现有证据不证明定量定位精度、跨场景鲁棒性、完整
  数据竞争自由、跨发行版兼容或 DDS/Driver2/累计磁盘有界。用户取消的长期
  连续运行验收不再是风险待办或完成条件。
- 已确认的七期工程范围没有剩余实现项。后续若需要，可由 CCA 独立人工审查
  第六期/第七期完整 diff；定量精度、跨场景或新发行版验证属于另行授权，
  不是本次归档尾项。不 push、不创建 PR、不发布部署。
- `AGENTS.md`、`重构已完成内容总结.md` 的阶段前用户修改和未跟踪
  `mid360/` 必须继续保持原样，不进入七期最终里程碑。
