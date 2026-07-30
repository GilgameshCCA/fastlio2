# 第四期同步参考字符化

本文件只记录 `phase4_start_head`
`96bab758e09490d2baad465a5f365fd1e7bddd0f` 的同步 ROS 1 协调、前端、
IMU 和映射行为。它是第四期异步运行时的输入参考，不是新的生产设计，也
不允许测试复制 FAST-LIO2 算法。

证据来自 `src/laserMapping.cpp`、`src/ros1/frontend_pipeline.*`、
`src/core/sensor_frontend.cpp`、`src/core/imu_processor*`、
`src/core/mapping_engine.*`、`src/core/local_map.*` 和对应现有测试。
日志文本只用于核对可见副作用，不作为唯一行为证据。

## 同步协调顺序

1. ROS 1 的 LiDAR/IMU 回调先完成消息有限性校验和核心值转换，再调用
   `SensorFrontend::pushLidar()` 或 `pushImu()`；每次结果只聚合到
   `EpochCoordinatorState`，适配器拒绝单独计数。
2. 同一轮 `ros::spinOnce()` 返回后，`coordinateAfterSpinOnce()` 先归约
   最新 epoch、拒绝、淘汰和 reset。已有 processor 输入后的拒绝/淘汰，
   非 self-sync reset，以及 processor 输入后的 self-sync 都锁存 X。
3. 已锁存 X 时不再取组。否则 `tryGetMeasurement()` 同步执行取组和点云
   预处理；not-ready 只等待，形状矛盾或 epoch 不一致锁存 X。
4. 第一组 ready measurement 只把 LiDAR begin 提交为
   `first_lidar_time_seconds`，返回 `kSkipFirst`，不调用
   `MappingEngine::process()`。
5. 下一组 ready measurement 才把 `processor_received_group` 置为 true，
   然后同步调用 `MappingEngine::process()`。初始化组不产生正常输出；
   完成初始化的那一组设置 `initialization_completed`，ROS 只打印一次
   “IMU Initial Done”。
6. 成功传播必须携带与当前 group 的 epoch、LiDAR begin/end 和精确处理
   end 相等的 proof。空扫描、首次地图点数不足、首次地图建立和已有地图
   下采样点不足均无正常输出。
7. 已有地图上的 IEKF 更新先捕获 pre-state，再捕获 post-state 和当前
   covariance；地图提交成功后才设置 `output_eligible` 并形成固定五阶段
   顺序。地图提交异常返回 fault，不能产生正常结果。
8. ROS 按 `pre-update log → measurement diagnostics → current odometry
   → map commit marker → path/cloud/PCD/statistics` 消费固定阶段；重复、
   越界或缺失阶段会在节点侧锁存运行 fault。

## 三个首次边界

| 边界 | 提交位置 | 提交后的事实 |
| ---- | -------- | ------------ |
| 首组时间锚点 | 第一组 ready measurement 的 `kSkipFirst` 分支 | `first_measurement=false` 且 `first_lidar_time_seconds` 存在；尚未设置 `processor_received_group`，尚未调用 mapping |
| processor 首次接收 | 下一组 ready measurement 的 `kProcess` 分支 | `processor_received_group=true`；该组随后进入 mapping，即使 mapping 仍只做 IMU 初始化 |
| 首次 mapping 调用 | 上一边界之后的同一同步循环 | 可能返回 initializing；它不是会话开始拥有时间状态的边界 |

因此 D4-3 采用首组时间锚点作为会话状态分界与现有源码一致；任务 0.3
记录的 self-sync、回退、gap、capacity、淘汰和拒绝分支没有发现相反证据。

## 五类点云产品

五类产品的元素类型均为 `pcl::PointXYZINormal`。逐点等价字段固定为
`x/y/z/intensity/normal_x/normal_y/normal_z/curvature`；逐云 metadata
固定为 `header.seq/header.stamp/header.frame_id`、`width`、`height`、
`is_dense`、四元 `sensor_origin_` 和 x/y/z/w `sensor_orientation_`。
同步 view 只在同一 `MappingEngine` 下一次 `process()` 或析构前有效。

| 产品 | 当前生成门禁 | 当前 ROS 1 消费者 |
| ---- | ------------ | ----------------- |
| `undistorted_lidar` | `kUpdated` 且地图提交成功；IMU 去畸变存储直接形成 view | 当前节点不直接发布；现有映射测试和第四期等价参考消费 |
| `downsampled_lidar` | `kUpdated` 且地图提交成功；匹配必需的 LiDAR-frame 下采样存储形成 view | 当前节点不直接发布；现有映射测试和第四期等价参考消费 |
| `undistorted_world` | 上述成功路径且 `MappingOutputRequest::undistorted_world=true` 时执行完整点云变换 | dense `/cloud_registered` 或 PCD 累加；二者均关闭时不物化 |
| `downsampled_world` | 匹配/地图事务必需；只在 `kUpdated` 成功结果暴露 view | 非 dense `/cloud_registered` |
| `undistorted_imu_body` | 上述成功路径且 `MappingOutputRequest::undistorted_imu_body=true` 时执行完整点云变换 | 开启 body 发布时的 `/cloud_registered_body` |

fault 结果不暴露任何正常点云 view；关闭的两个可选完整点云既不变换也不
暴露 storage。第四期把五类产品都改成调用方显式启用，但不得改变开启后的
点、顺序、字段或 metadata。

## 当前中断、fault 和诊断来源

| 来源 | 当前同步行为 | 第四期闭合解释 |
| ---- | ------------ | -------------- |
| LiDAR/IMU raw 回退 | 前端原子建立新 epoch，保留合法触发值；ROS 在既有 processor 状态后锁存 X | 锚点后冷启动新 session；锚点前重建当前冷启动对象 |
| raw IMU gap `>0.020001 s` | 与 raw IMU 回退相同的 epoch reset | `ImuGap` 会话中断 |
| LiDAR/IMU capacity reset | 新合法触发值成为新 epoch 首值 | `LidarCapacity` 或 `ImuCapacity` 会话中断 |
| LiDAR 容量淘汰 | 保留新 LiDAR，淘汰最老完整未处理帧；processor 开始后 X | `LidarEviction` 会话中断，仅交接新 LiDAR |
| self-sync 建立时间域 | 清旧时间历史，保留触发 LiDAR 和自动 offset | `SelfSyncEstablished` 会话中断并一次性交接两者 |
| 输入有效性/适配器拒绝 | 计数；processor 开始后 X | 锚点后 `InputRejected`/`ExternalInputLoss`，无非法触发值 |
| mapping preflight | 非有限 group/first time、时间关系错误或 source 点超 80000 | `TerminalFault`，原因为 invalid input 或 source capacity |
| IMU 处理/proof | processor fault，或精确 end/group proof 缺失或不一致 | `TerminalFault`，原因为 IMU processing 或 propagation proof |
| 地图提交 | 插入异常，晚期统计可保留但无正常结果 | `TerminalFault`，原因为 map commit |
| 协调不变量 | pending 事件未归约、epoch/group/status/阶段矛盾 | `TerminalFault`，原因为 internal invariant |

当前初始化完成来源只有 `ImuProcessResult::initialization_completed`，并由
`MappingResult` 原样带到协调器。当前诊断字段来源如下：

- 前端：接受、拒绝、LiDAR 淘汰、reset 原因、epoch 和累计输入计数。
- ROS 适配：进入核心前的转换拒绝数。
- IMU：initializing/propagated/fault、精确 processed end、初始化完成位。
- 映射：process/fault 枚举、传播 proof、完整 pre/post state、23×23
  covariance、36 槽当前 Odometry covariance、点数/匹配/地图统计、阶段
  计数和墙钟 timing。
- 运行协调：first measurement、时间锚点、processor/progression 位和
  fault latch。第四期只把这些闭合为值状态，不公开队列、EKF 或地图内部。

## 第四期最小公开字段

| 值 | 必需字段 |
| -- | -------- |
| 正常帧 | `session_id`、LiDAR begin/end、post-update state、完整 23×23 covariance、当前 36 槽 Odometry covariance、现有统计/timing、显式请求的点云产品 |
| `SessionStarted` | 新 `session_id` |
| `SessionInterrupted` | 旧/新 `session_id`、闭合 reason |
| `ImuInitializationCompleted` | 当前 `session_id`、对应 LiDAR end |
| `TerminalFault` | 当前/最近 `session_id`、闭合 fault reason |
| 只读状态 | 生命周期、当前/最近 `session_id`、输入/结果/池耗尽累计数、terminal fault、`event_delivery_failed` |

控制事件闭合集合只有 `SessionStarted`、`SessionInterrupted`、
`ImuInitializationCompleted` 和 `TerminalFault`。结果与事件都不需要
线程 ID、墙钟调度顺序、日志字符串或地址。

## 构造、无输入和销毁

- 当前 ROS 1 没有核心 `start()/stop()`。节点先构造 `SensorFrontend`，
  再构造 `MappingEngine`，随后建立 subscriber/publisher 并进入单线程
  `spinOnce()`/mapping 循环；没有输入时 5000 Hz rate sleep，不产生组或
  输出。
- `MappingEngine` 构造 `LocalMap` 时，ikd-Tree 构造函数立即创建其既有
  rebuild pthread；这是算法组件内部线程，不是第四期映射调度线程。
- SIGINT、ROS shutdown 或运行 fault 退出循环；节点先完成既有 PCD/log
  收尾。对象析构链释放 `MappingEngine → LocalMap → KD_TREE`，
  `KD_TREE::~KD_TREE()` 设置终止位并 `pthread_join()` rebuild thread。
- 第四期新增的一个映射工作线程必须由 `FastLioCore::start()` 创建并由
  `stop()`/析构 join；不得改变上述 ikd-Tree 内部线程的创建、算法或 join。

## 参考边界

现有 fixture 已逐字段覆盖前端分组/epoch、IMU 初始化/传播、状态、
covariance、点云、metadata、匹配、地图和 fault。第四期 manifest 只引用
这些权威输入和 expected，不复制其数值；新增 expected 只描述 session、
事件、输出选择、队列压力和它们到既有逐字段 oracle 的映射。真实录包、
回调墙钟时序和线程调度不进入可复现金标准。
