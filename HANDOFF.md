# HANDOFF

## 当前阶段

第三期匿名审查整改已完成。实现检查点为
`20cd3d806c17717e3dff3236c2dd6e3c71c20654`；完整交付由主题为
`milestone(phase3-review-fix): close anonymous review findings` 的里程碑
commit 唯一定位。逐项判断、权衡和执行证据见
[已归档整改任务](重构文档/重构执行文档/归档/三期匿名审查整改任务.md)；
原第三期任务继续作为历史记录保留，不改写旧结论发生时的提交。

## 最近交付与验证

- 不可取得的 ikd-Tree gitlink 已改为父仓库同路径 vendored 源码；全新
  `git clone --no-local --recurse-submodules` 不借用本机对象即可独立
  配置、构建并通过无 ROS `4/4` CTest。
- 地图统计不再轮询，既有 timing 阶段/CSV 语义已恢复；完整世界/IMU 点云
  按发布和 PCD 需求生成，ROS 直接转换核心 PCL cloud，不再二次深复制。
- 两个 fault 接缝均位于真实 `Add_Points()` 之后；tests-off mapping archive
  经 `nm` 确认不含仅测试快照/接缝符号。ROS 消费核心 `logical_stages`，
  Odometry、TF、点云和 PCD 适配已有编译执行测试。
- 全新 Release `4/4`、严格 ASan/LSan/UBSan `4/4`、ROS/catkin 固定
  `8/8` xUnit、36-case fixture/7 文件哈希、7 regions/8 state groups
  字符化、32 参数/8 topic 接口 guard 和 `git diff --check` 全部通过。
- 旧里程碑/整改后同套 `mapping_engine_test` 三次结果分别为
  `1.75/1.75/1.76 s`、`1.92/1.92/1.92 s`；最大 RSS 分别为
  `103320/103828/103312 KiB`、`103568/103412/103616 KiB`。新增 fault、
  输出门控和旋转测试使整套耗时不可直接当作逐帧回退，RSS 未出现实质增长；
  10000 个关闭输出帧的计数验证为零次额外全点云变换。

## 风险与下一步

- 没有真实 Mid-360 录包，仍不能宣称真实精度、地图质量、积压行为或
  72 小时稳定性；进入生产结论前应补真实录包与接近容量扫描基准。
- 当前宿主 TSan 运行时不可用，ikd-Tree 数据竞争自由未证明。
- `pcd_save.interval=-1`、Path/PCD 缓冲和部分 ikd-Tree 状态仍无通用长期
  上界；本次按已确认兼容边界未改变默认策略。
- 两份用户维护的未暂存 patch 保持原指纹且未进入任何整改提交；后续工作
  继续避免覆盖它们。
