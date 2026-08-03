# FAST-LIO ROS 2 薄适配包

`fast_lio_ros2` 是安装后 `fast_lio::core` 的普通 ROS 2 consumer。它把
Livox Mid-360 和 IMU 消息转换为公开核心值类型，在容量固定的调用方队列中
交接 move-only 结果，再由唯一输出线程完成 ROS/TF、Path、PCD、状态文件和
日志输出。它不包含状态估计、同步、IMU、地图或 ikd-Tree 算法。

本包只安装可执行文件、config/launch/RViz 资源和根 `LICENSE`，不安装 C++
适配库 API。package manifest、安装许可证和仓库根许可证均为 GPLv2。
其他模块只能通过 ROS graph、参数和已安装资源使用它；不得 include `src/`
下的内部头或直接修改 output channel、runtime output、logger 的内部状态。

## 已验证环境与证据边界

第五期在 Ubuntu 22.04、ROS 2 Humble、rclcpp 16.0.19、
livox_ros_driver2 1.2.6、Livox-SDK2 v1.3.1 上实测；CycloneDDS 1.3.4 为
主路径，Fast DDS 6.2.10 完成交叉端到端验证。该结果不能外推为全部 ROS 2
发行版、RMW、Driver2 版本或操作系统均已通过。

第六期最终 CycloneDDS 进程验收在同一类安装环境完成 60 秒预热和 600 秒
评估：3000 个 200 ms 样本、20 个非重叠趋势窗口、130 次冷会话替换。
RSS 最大/P99 为 `40980/40976 KiB`，95% 斜率上界 `41.60 KiB/min`；PSS
最大/P99 为 `34121/34117 KiB`，斜率上界 `41.88 KiB/min`。这些是具体环境
证据，不是跨机器或 RMW 的生产硬上限。按用户缩测授权，最后一项格式化
修复后未再执行三次重复、无输入对照或 Fast DDS 长测。

约 87.54 秒的用户录包以 1.0× 验证了 874 帧 LiDAR、17479 条 IMU 和
871 个 ROS 2 输出结果，但录包没有独立真值且不随 clone 分发。它不证明
定量定位精度、跨场景鲁棒性或 72 小时稳定性。TSan 因宿主运行时不可用；
Sanitizer、Helgrind 和定向压力结果不等价于完整的数据竞争自由证明。

## 安装与运行

### 两步构建

第一步将 ROS-free 核心安装到仓库外前缀。示例从仓库根目录执行：

```bash
export FAST_LIO_CORE_PREFIX=<absolute-core-install-prefix>
cmake -S . -B build/core \
  -DFAST_LIO_BUILD_ROS1=OFF \
  -DBUILD_TESTING=ON \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX="${FAST_LIO_CORE_PREFIX}"
cmake --build build/core --parallel
ctest --test-dir build/core --output-on-failure
cmake --install build/core
```

第二步先 source ROS 2 Humble 与已构建的 Driver2 环境，再让 colcon 只消费
核心安装前缀：

```bash
source <ros2-humble-setup>/setup.bash
source <livox-driver2-workspace>/install/setup.bash
export FAST_LIO_CORE_PREFIX=<absolute-core-install-prefix>
colcon build \
  --base-paths ros2 \
  --packages-select fast_lio_ros2 \
  --build-base build/ros2 \
  --install-base install/ros2 \
  --cmake-args \
    -DBUILD_TESTING=ON \
    -DCMAKE_BUILD_TYPE=Release \
    "-Dfast_lio_DIR=${FAST_LIO_CORE_PREFIX}/lib/cmake/fast_lio"
colcon test \
  --build-base build/ros2 \
  --install-base install/ros2 \
  --packages-select fast_lio_ros2
colcon test-result --test-result-base build/ros2 --verbose
```

配置会拒绝位于 FAST-LIO 源码树内的核心前缀或公开 include 路径。正常依赖
只能是安装生成的 `fast_lioConfig.cmake` 和目标 `fast_lio::core`；不得用
`add_subdirectory()`、相对源码 include、内部 archive 或测试接缝绕过它。
`builtin_interfaces` 等直接 ROS 依赖由 manifest 和 ament 显式声明；
`fast_lio` 本身是仓库外安装的纯 CMake package，不机械声明为 ament/rosdep
包。跨机器或移动核心安装前缀的可重定位部署契约尚未建立，若需要应单独验证。

### 启动

Driver2 生命周期不由本包管理。先按 Driver2 文档启动 Mid-360，使其发布
`livox_ros_driver2/msg/CustomMsg` 和 `sensor_msgs/msg/Imu`，再从纯安装环境
启动本包：

```bash
source <ros2-humble-setup>/setup.bash
source <livox-driver2-workspace>/install/setup.bash
source <fast-lio-ros2-workspace>/install/ros2/setup.bash
ros2 launch fast_lio_ros2 mapping_mid360.launch.py rviz:=true
```

只运行节点时使用 `rviz:=false`。调试入口为：

```bash
ros2 launch fast_lio_ros2 gdb_debug_example.launch.py
```

SIGINT、外部 ROS context shutdown 和 node 主动停止均走受控关闭路径。
output worker 因核心 TerminalFault、adapter/队列 fault 或 ROS/TF/文件/日志
sink 故障而非成功终止时，会先发布 terminal snapshot，再一次性通知 node
关闭输入和自身 context；`spin()` 无需 SIGINT 即可返回，进程返回非零。
输出线程不直接调用 node `stop()`，避免 self-join。停止只保证待 drain 工作
单元数有界，不保证不可取消的 DDS publish 或文件调用具有硬墙钟上限。

## 接口契约

### 参数

安装资源 `share/fast_lio_ros2/config/mid360.yaml` 定义与 ROS 1 冻结接口
一一对应的 32 项参数，分为：

- 发布：`publish/path_en`、`publish/scan_publish_en`、
  `publish/dense_publish_en`、`publish/scan_bodyframe_pub_en`。
- 输入和运行路径：`common/lid_topic`、`common/imu_topic`、
  `common/time_sync_en`、`common/time_offset_lidar_to_imu`、
  `common/output_directory`。
- 算法构造值：`max_iteration`、`map_file_path`、三个 `filter_size_*`、
  `cube_side_length`、`mapping/det_range`、`mapping/fov_degree`、四个
  `mapping/*_cov`、`preprocess/blind`、`preprocess/lidar_type`、
  `preprocess/scan_line`、`point_filter_num`、`feature_extract_enable`、
  `runtime_pos_log_enable`、`mapping/extrinsic_est_en`、
  `mapping/extrinsic_T` 和 `mapping/extrinsic_R`。
- PCD：`pcd_save/pcd_save_en` 和 `pcd_save/interval`。ROS 2 默认 interval
  为 50，合法范围为 `[1, 100]`；ROS 1 的 `-1` 无界累积在 ROS 2 中被拒绝。

整数和浮点参数先使用 ROS 2 INTEGER/DOUBLE，再检查目标 C++ 类型范围；
数组维数、有限性和算法约束在构造前校验。核心配置成功构造后才创建运行
文件和 ROS publisher，因此非法核心配置不会截断上一轮日志。算法和输出
参数不支持运行期更新，parameter callback 会拒绝此类修改。

ROS 2 的 32 项冻结参数没有新增地图容量参数；它使用公开核心
`MappingConfig::maximum_published_map_nodes` 的默认值 `500000`。需要不同
上限的非 ROS consumer 可在构造期使用公开范围 `80000..500000`。安装节点
通过结构化 `map_statistics` 日志报告已发布节点、同时存活节点及高水位、
两倍节点上限、重建日志高水位和 262144 槽上限，不提供运行期修改接口。

### Topic、frame 与 QoS

所有实体使用 KEEP_LAST、VOLATILE、AUTOMATIC liveliness，deadline 和
lifespan 为默认无限值。

| 方向 | Topic / 类型 | QoS | Frame 与门禁 |
| ---- | ------------ | --- | ------------ |
| 订阅 | `/livox/lidar` / `livox_ros_driver2/msg/CustomMsg` | RELIABLE, depth 4 | 名称由 `common/lid_topic` 配置 |
| 订阅 | `/livox/imu` / `sensor_msgs/msg/Imu` | RELIABLE, depth 256 | 名称由 `common/imu_topic` 配置 |
| 发布 | `/cloud_registered` / `sensor_msgs/msg/PointCloud2` | BEST_EFFORT, depth 1 | `camera_init`；`scan_publish_en` |
| 发布 | `/cloud_registered_body` / `sensor_msgs/msg/PointCloud2` | BEST_EFFORT, depth 1 | `body`；另需 `scan_bodyframe_pub_en` |
| 发布 | `/cloud_effected`、`/Laser_map` / `sensor_msgs/msg/PointCloud2` | BEST_EFFORT, depth 1 | 保留 advertise，但不发布数据 |
| 发布 | `/Odometry` / `nav_msgs/msg/Odometry` | RELIABLE, depth 10 | parent `camera_init`，child `body`；每个保留结果 |
| 发布 | `/path` / `nav_msgs/msg/Path` | RELIABLE, depth 1 | `camera_init`；启用后每十个保留结果 |
| 发布 | `/tf` / dynamic TF | RELIABLE, depth 10 | `camera_init -> body`，时间为 LiDAR end |

`/path` 的 header stamp 固定为 node 启动时间；每个 pose 使用对应 LiDAR end
时间。Odometry 使用当前 post-update state 和当前帧 covariance，twist 为零。
输入 adapter 保留 Mid-360 点顺序、米、offset nanoseconds，以及 IMU 原生
specific force `g` 和 `rad/s`；不旋转或换算单位。两个目标 RMW 的验收工具
可从发布/接收计数计算端到端 delivery gap，但生产节点没有对应诊断字段，
也无法把 gap 归因 DDS message-lost。因此两个输入的 DDS loss 均报告
`unknown`，不能从计数差推断 DDS 丢失数。

### Launch 与 RViz

`mapping_mid360.launch.py` 启动 `fast_lio_ros2/fastlio_mapping`，节点名为
`laserMapping`，加载安装后的 `config/mid360.yaml`，并按 `rviz` 参数可选
启动 RViz 2。`launch_prefix` 可覆盖为空间分隔的调试前缀。RViz fixed frame
为 `camera_init`，默认启用 `/cloud_registered`、`/Odometry` 和 `/path`；
两个只 advertise 点云保持禁用。

## 队列、故障与内存边界

- 核心拥有 `Q+2=6` 个结果槽；适配层调用方队列严格为 `Q=4`。队列满时
  先释放最旧租约再保留最新结果，不阻塞或扩容。该结果会一致缺失于 ROS、
  TF、Path、PCD、状态/timing 和运行统计。
- 控制事件 FIFO 容量为 8，producer fault 为单槽。结果、事件和 producer
  fault 在同一 channel 锁内取得单调 `delivery_sequence`；输出线程总是先
  消费最小有序项，只在没有有序候选时合并一次真实 LiDAR/IMU 输入计数。
  channel 不保留没有生产数据源的 discontinuity 或 delivery-gap 状态。
- 结果输出固定为 11 个 sink：Odometry、TF、registered cloud、body cloud、
  Path、PCD、pre-state、post-state、position、timing、frame log。首个失败
  会锁存主/次原因、完成/失败/跳过 mask 和可能外部副作用，关闭入口并释放
  未启动项；不重试、不回滚已完成 sink，也不禁用失败 sink 后继续。
- Path 每个 session 最多保留最近 1000 个 pose。PCD 单段最多 100 个保留
  结果且最多 1000000 点；文件名为
  `PCD/scans_<session_id>_<segment_index>.pcd`，session 切换或正常关闭会
  flush 非空段。单帧超过点数上限会受控失败。Path 的工作/候选 vector 和
  PCD 点/header 容器都复用既有容量；PCD 由原生文件描述符按 header、点行
  顺序写入，不构造完整段文本副本。
- `Log/mat_pre.txt` 始终按保留结果流式写；启用
  `runtime_pos_log_enable` 后另写 `mat_out.txt`、`pos_log.txt` 和
  `fast_lio_time_log.csv`。`dbg.txt` 保持有限空文件，旧 `imu.txt` 不创建。
  四个当前行字符串由唯一输出消费者复用，浮点格式保持既有精度和字段顺序，
  不为每个结果创建临时字符串流。
  运行日志契约包含 29 个可达 reason，只保留固定计数、限频状态和最新诊断，
  不保存进程全历史。
- `common/output_directory` 非空时解析为绝对输出根；为空时优先使用
  `$ROS_HOME/fast_lio`，否则使用 `<current-working-directory>/fast_lio`。
  `Log/` 与 `PCD/` 在该根下创建，打开、写入或 final flush 失败均在 terminal
  snapshot 后关闭节点 context，并使进程非零退出。

公开核心另约束地图与 ikd-Tree：已发布树最多
`maximum_published_map_nodes` 个非哨兵节点，同时存活的已发布树、重建
候选和待删旧树节点合计不超过其两倍，重建日志固定 262144 槽；预检拒绝
不改地图，部分提交后容量故障进入 `kMapCapacity` TerminalFault。ROS 2
适配层不能访问或修改这些内部 owner，只读取 `CoreState::map_memory` 值快照。

上述上界仍不覆盖 DDS/Driver2 缓冲、第三方库、其他进程、输出文件总数或
累计磁盘占用，也不证明任意输入、RMW、机器或 72 小时运行的通用 RSS 上界。

## 模块契约

| 模块 | 关键接口和所有权 | 禁止调用或反模式 |
| ---- | ---------------- | ---------------- |
| `parameter_config` | node 构造期声明、读取、校验 32 项参数并生成核心/输出配置 | 运行期动态重配置；把 ROS 参数状态传入核心 |
| `mid360_message_adapter`、`imu_message_adapter` | 无状态纯转换；闭合 outcome；失败时目标不变 | 核心调用、同步、单位转换、轴旋转、日志、I/O |
| `output_channel` | 同一锁拥有有界队列、序号、真实输入计数、诊断代际和终止快照 | 由 sink 或输入 callback 直接改内部状态；锁内调用外部 sink；保存无生产来源的 gap/discontinuity |
| `output_worker` | 唯一线程选择来源、提交水位、执行故障截断，并在 snapshot 后发出一次 completion | 乱序消费、失败后重试/继续、从其他线程调用 sink、直接停止并 join 自身 |
| `result_adapter` | 在 sink bit 0 前准备 ROS 消息和文件行，无外部副作用 | publish、写文件、保留结果视图或修改队列 |
| `ros_output_publisher` | 只在输出线程发布已准备消息和 TF | 消息转换、Path/PCD/日志、从核心或输入 callback 发布 |
| `runtime_output` | 独占并复用 Path 候选、PCD 点/header 和当前状态/timing 行；以串行文件接口提交 | ROS publish、日志策略、访问核心/channel 内部状态；跨下一次 prepare 保留候选引用 |
| `runtime_logger` | 独占稳定 reason/level/throttle/session 计数，并按值记录公开地图统计 | 递归记录 log-sink failure；修改运行输出、核心或地图状态 |
| `production_output_sink` | 按冻结顺序组合窄 publisher/output/logger 接口 | 绕过 output worker、改变 sink 顺序或隐藏部分副作用 |
| `fast_lio_node` | 先校验核心配置，再组装运行输出、ROS 实体、channel、worker 和生命周期；worker 故障时关闭输入及自身 context | 拥有算法状态；配置失败前创建输出副作用；在 callback 做转换后的重工作或等待；管理 Driver2 |

源码中的每个函数/方法注释说明其作用和关键接口；模块级注释集中说明线程、
单位、生命周期、错误语义和禁止跨模块调用。修改职责时必须同步更新这些
契约，而不是让调用方依赖 `src/` 内部状态。

## ROS 1 回归

第六期仍没有删除或异步化 ROS 1。验证 ROS 2 后仍需在已 source ROS 1 与
`livox_ros_driver` 的全新 catkin 工作区运行：

```bash
catkin_make -DCMAKE_BUILD_TYPE=Release
catkin_make run_tests
catkin_test_results --all build/test_results
catkin_make install
```

冻结结果为精确 8 项 xUnit、0 error/failure/skip，32 参数、8 topic 和接口
摘要 `536b0d4958ef`。这证明当前阶段仍保留 ROS 1 回归入口，不表示
ROS 1 与 ROS 2 将被永久双栈维护，也不表示 ROS 1 已退役。
