# HANDOFF

## 当前阶段

第三期匿名审查二次整改已完成。实现检查点为
`2e48270854187abe219ecf545574f1722acbd234`；完整交付由主题为
`milestone(phase3-review-fix): close second review findings` 的里程碑
commit 唯一定位。第二轮复审判断、选择和执行证据见
[已归档二次整改任务](重构文档/重构执行文档/归档/三期匿名审查二次整改任务.md)；
第一轮整改和原第三期任务继续作为历史记录保留。最终外部复审以
`8.7/10` 接受该里程碑，结论为 0 blocking、0 major，无需继续代码整改。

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

## 风险与下一步

- 没有真实 Mid-360 录包，仍不能宣称真实精度、地图质量、积压行为或
  72 小时稳定性；当前无需为此重开三期，取得录包后再建立独立的真实数据
  验收任务和接近容量扫描基准。
- 当前宿主 TSan 运行时不可用，ikd-Tree 数据竞争自由未证明。
- `pcd_save.interval=-1`、Path/PCD 缓冲和部分 ikd-Tree 状态仍无通用长期
  上界；本次按已确认兼容边界未改变默认策略。
- 两份用户维护的未暂存 patch 保持原指纹且未进入任何整改提交；后续工作
  继续避免覆盖它们。
