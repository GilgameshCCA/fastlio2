# HANDOFF

## 当前阶段

三期最终里程碑 `ab913272257051d36b2ecb8ff4f98ec970aa3b11` 已因匿名
审查重新进入 `phase3-review-fix`。源码核对确认原“0 blocking、0 major”
结论不成立：ikd-Tree gitlink 指向官方远端不可取得的本地提交，实时主循环
还存在地图统计轮询、计时语义漂移、无条件全点云变换/复制、伪晚期 fault
接缝和生产归档残留测试符号等问题。

当前任务与逐项判断见
[三期匿名审查整改任务](重构文档/重构执行文档/三期匿名审查整改任务.md)。
固定修复起点为 `ab913272257051d36b2ecb8ff4f98ec970aa3b11`；旧三期任务
仍作为历史交付记录保留在
[归档](重构文档/重构执行文档/归档/三期重构任务.md)，不改写历史 commit。

## 已确认的整改边界

- 将当前 3 文件 ikd-Tree 精确转为父仓库同路径 vendored 源码，删除不可
  复现 gitlink；保持 include/CMake 路径和 D3-12 哨兵修复，用全新 clone
  验证交付。
- 地图有效点统计改为非阻塞快照；恢复旧 timing 字段阶段边界；成功帧全量
  世界/IMU 点云按 ROS 实际需要生成，并消除 view 到 PCL 的二次完整复制。
- 把 fault 接缝移到两次真实 `Add_Points()` 之后；生产 tests-off archive
  移除所有仅测试快照符号；ROS 按核心 `logical_stages` 消费结果，并给
  Odometry、TF、点云和 PCD 适配增加运行测试。
- 旋转校验采用能接受有限精度合法标定但拒绝反射/明显非正交矩阵的有界
  工程容差；固定 720000 行 timing 数组改为保留 CSV 语义的动态行存储。
- 保留既有 `pcd_save.interval=-1`、Path/PCD 长期无上界、真实 Mid-360
  录包缺口和当前宿主 TSan 不可用等风险，不在本次擅自改变运行策略。

## 当前证据与下一步

- 官方 `fast_lio` 远端仍固定在 `e2e3f4e`，不含父仓库 gitlink
  `3f5917e`；GitHub commit 查询返回 422，本机仅因
  `.git/modules/include/ikd-Tree` 缓存对象而可构建。
- 旧里程碑 Release `mapping_engine_test` 三次基线为
  `1.75/1.75/1.76 s`，最大 RSS 为 `103320/103828/103312 KiB`。
- 下一步先建立定向失败证明，再实施上述修复；之后执行无 ROS Release、
  严格 ASan/LSan/UBSan、ROS/catkin 固定 xUnit、production archive
  `nm`、fixture/接口 guard、性能复测及全新 clone 复现验证。
- 两份用户维护的未暂存 patch 继续受保护，不进入本次提交；不推送、不建
  PR、不发布或部署。
