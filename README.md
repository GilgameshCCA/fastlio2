# FAST-LIO — Mid-360 重构分支

当前生产输入只支持 Livox Mid-360：ROS 1 回归入口使用
`livox_ros_driver/CustomMsg`，ROS 2 入口使用
`livox_ros_driver2/msg/CustomMsg`。一期已经提取不依赖 ROS、catkin 或 Livox
消息类型的 C++17 预处理核心，并保留 ROS 1 节点作为临时回归入口；二期
建立了 ROS-independent 输入前端、扫描/IMU 分组、容量、epoch，以及
ROS-free IMU 初始化、传播、去畸变和故障原子性契约。三期又建立了内部
同步 `MappingEngine`，由其独占 EKF、`ImuProcessor`、局部地图/ikd-Tree、
点面匹配和逐帧 scratch；生产 ROS 1 节点现在只保留参数、调度、发布、
TF、日志和 PCD 输出。匿名审查整改又把 ikd-Tree 改为父仓库可复现的
vendored 源码，恢复非阻塞统计/timing 契约，并按需生成完整输出点云。
第二轮复审进一步把 mapping 测试宏隔离到 testable archive，生产和 ROS
翻译单元统一使用无测试宏的类型定义，并恢复控制台 legacy pre-map 计时。
固定回归覆盖消息输入至真实映射核心、完整 IEKF `x/P`、地图维护、当前
协方差、ROS 结果转换和接口 guard。第四期已经新增稳定安装目标
`fast_lio::core` 和 PIMPL `FastLioCore`：一个工作线程、冷启动估计
session、四类控制事件、固定 `Q+2` 结果池、只读移动租约及按需点云产品
均已实现并通过安装 consumer、数值组合、并发/生命周期、Sanitizer、
ROS 1 和真实录包验证。第五期又新增独立 `fast_lio_ros2` ament consumer，
完成有界结果交接、单输出线程、ROS/TF、Path/PCD/timing/log、launch 和
RViz 2 的纵向闭环。第六期进一步固定地图物理节点和 ikd 重建日志上界，
消除五近邻/点面匹配热路径的可避免分配，约束冷会话替换峰值，并使 ROS 2
Path、PCD、状态和 timing 输出复用有界保留缓冲。ROS 1 仍使用同步内部入口
并继续作为冻结回归。

一期最后代码提交为
`3ad1f98027316fd3a5b05f2bff11351b799d404e`，完整一期交付由 annotated tag
`phase1-final` 唯一标识；首次归档提交 `0b54e9061e1f7672e6bacab52547b99bbb64e5d9`
只作为历史检查点保留。二期已验收实现与测试由 commit
`72ceb58dcac418a05b5a54cb1a03d4bb006f5e77` 定位；阶段文档已经归档，
完整二期交付由主题为
`milestone(phase2): complete input and IMU frontend refactor` 的历史
里程碑 commit 定位。复审修复实现由
`8c91b2a02e0eb74ceae247bad7f1bf21987435fa` 定位，最终修复交付由主题为
`milestone(phase2-review-fix): close anonymous review findings` 的历史
里程碑 commit 唯一定位。三期冻结参考 commit 为
`d7a2d01135912a37ee2f76456f1d88ce92fcc7c4`，实现检查点为
`1e33b4788e21ac2d22996a3def7e6edf2a3ed2af`，V10b 测试接缝修复提交为
`bcfe65a69cc0d0708774200ba41292398a63d9da`；原完整交付由主题为
`milestone(phase3): complete synchronous mapping core refactor` 的
`ab913272257051d36b2ecb8ff4f98ec970aa3b11` 定位。匿名审查整改实现由
`20cd3d806c17717e3dff3236c2dd6e3c71c20654` 定位，最终整改交付由主题为
`milestone(phase3-review-fix): close anonymous review findings` 的里程碑
commit 唯一定位。二次整改实现由
`2e48270854187abe219ecf545574f1722acbd234` 定位，最新完整交付由主题为
`milestone(phase3-review-fix): close second review findings` 的里程碑
commit 唯一定位。三期验收时仓库没有真实 Mid-360 录包，因此该历史验收只
覆盖确定性数值、模块边界、合成容量、构建、接口和无输入启停。当前工作树
已于 2026-07-30 使用用户提供的约 87.54 秒录包完成独立等速端到端验证，
关闭了单包真实运行、实时性和定性地图缺口；没有独立真值且时长有限，仍不
代表定量定位精度、闭环精度、72 小时稳定性或完整端到端等价。验证证据见
[已归档 Mid-360 真实录包验证](重构文档/重构执行文档/归档/Mid-360真实录包验证.md)。详细阶段状态见
[一期重构任务](重构文档/重构执行文档/归档/一期重构任务.md)，简要说明见
[一期完成内容总结](重构文档/重构执行文档/重构已完成内容总结.md)；二期
状态和证据见
[已归档二期重构任务](重构文档/重构执行文档/归档/二期重构任务.md)和
[已归档二期复审修复任务](重构文档/重构执行文档/归档/二期复审修复任务.md)；
三期历史见[已归档三期重构任务](重构文档/重构执行文档/归档/三期重构任务.md)，
第一轮整改见[已归档三期匿名审查整改任务](重构文档/重构执行文档/归档/三期匿名审查整改任务.md)，
最新整改见[已归档三期匿名审查二次整改任务](重构文档/重构执行文档/归档/三期匿名审查二次整改任务.md)。
第四期实现检查点为
`02b55925a916c4fa01642702cfa9297003632bb2`；任务、验证、审查和归档证据
见[四期重构任务](重构文档/重构执行文档/归档/四期重构任务.md)。匿名审查
整改实现检查点为 `387125f7be58a3649f0c5735e1164e262e8a69e8`，当前判断、
复现、修复和复验见
[四期匿名审查整改任务](重构文档/重构执行文档/归档/四期匿名审查整改任务.md)；
最终补充交付由主题为
`milestone(phase4-review-fix): close anonymous review findings` 的里程碑
commit 唯一定位。第五期实现检查点为
`722940edfdea002a8f5ac4dc4b4998a098b17bb9`；完整任务、统一验收、
V15a/V15b 和归档记录见
[五期重构任务](重构文档/重构执行文档/归档/五期重构任务.md)，ROS 2 安装、
运行、接口和内存边界见
[fast_lio_ros2 使用与模块契约](ros2/fast_lio_ros2/README.md)。匿名审查整改
关闭了输出故障无法自动退出、非法配置截断旧日志和许可证元数据冲突，并在
复审后完成并行测试隔离及不可达诊断删除；判断、修复和复验见
[五期匿名审查整改任务](重构文档/重构执行文档/归档/五期匿名审查整改任务.md)。
整改完整交付由主题
`milestone(phase5-review-fix): archive anonymous review remediation` 的本地
Git 里程碑唯一定位。

第六期实现检查点为 `168faab64145720d1ec8d07110185a6098ae0199`，主题为
`refactor(phase6): bound map and process memory`。地图/ikd-Tree、公开容量
fault、会话所有权、安装后进程证据和缩减复验边界见
[六期重构任务](重构文档/重构执行文档/归档/六期重构任务.md)。最终格式化修复后
只重跑相关单测和一次 CycloneDDS 600 秒长测；未把未重跑的 Fast DDS、
无输入对照或三次重复写成新证据。

## Related Works and Extended Application

**SLAM:**

1. [ikd-Tree](https://github.com/hku-mars/ikd-Tree): A state-of-art dynamic KD-Tree for 3D kNN search.
2. [R2LIVE](https://github.com/hku-mars/r2live): A high-precision LiDAR-inertial-Vision fusion work using FAST-LIO as LiDAR-inertial front-end.
3. [LI_Init](https://github.com/hku-mars/LiDAR_IMU_Init): A robust, real-time LiDAR-IMU extrinsic initialization and synchronization package..
4. [FAST-LIO-LOCALIZATION](https://github.com/HViktorTsoi/FAST_LIO_LOCALIZATION): The integration of FAST-LIO with **Re-localization** function module.
5. [FAST-LIVO](https://github.com/hku-mars/FAST-LIVO) | [FAST-LIVO2](https://github.com/hku-mars/FAST-LIVO2): A state-of-art LiDAR-inertial-visual odometry (LIVO) system with high computational efficiency, robustness, and pixel-level accuracy.

**Control and Plan:**

1. [IKFOM](https://github.com/hku-mars/IKFoM): A Toolbox for fast and high-precision on-manifold Kalman filter.
2. [UAV Avoiding Dynamic Obstacles](https://github.com/hku-mars/dyn_small_obs_avoidance): One of the implementation of FAST-LIO in robot's planning.
3. [UGV Demo](https://www.youtube.com/watch?v=wikgrQbE6Cs): Model Predictive Control for Trajectory Tracking on Differentiable Manifolds.
4. [Bubble Planner](https://arxiv.org/abs/2202.12177): Planning High-speed Smooth Quadrotor Trajectories using Receding Corridors.

<!-- 10. [**FAST-LIVO**](https://github.com/hku-mars/FAST-LIVO): Fast and Tightly-coupled Sparse-Direct LiDAR-Inertial-Visual Odometry. -->

## FAST-LIO
**FAST-LIO** (Fast LiDAR-Inertial Odometry) is a computationally efficient and robust LiDAR-inertial odometry package. It fuses LiDAR feature points with IMU data using a tightly-coupled iterated extended Kalman filter to allow robust navigation in fast-motion, noisy or cluttered environments where degeneration occurs. Our package address many key issues:
1. Fast iterated Kalman filter for odometry optimization;
2. Automaticaly initialized at most steady environments;
3. Parallel KD-Tree Search to decrease the computation;

## FAST-LIO 2.0 (2021-07-05 Update)
<!-- ![image](doc/real_experiment2.gif) -->
<!-- [![Watch the video](doc/real_exp_2.png)](https://youtu.be/2OvjGnxszf8) -->
<div align="left">
<img src="doc/real_experiment2.gif" width=49.6% />
<img src="doc/ulhkwh_fastlio.gif" width = 49.6% >
</div>

**Related video:**  [FAST-LIO2](https://youtu.be/2OvjGnxszf8),  [FAST-LIO1](https://youtu.be/iYCY6T79oNU)

**Pipeline:**
<div align="center">
<img src="doc/overview_fastlio2.svg" width=99% />
</div>

**New Features:**
1. Incremental mapping using [ikd-Tree](https://github.com/hku-mars/ikd-Tree), achieve faster speed and over 100Hz LiDAR rate.
2. Direct odometry (scan to map) on Raw LiDAR points (feature extraction can be disabled), achieving better accuracy.
3. Upstream FAST-LIO2 can be extended to multiple LiDAR families. This refactored branch intentionally retains only Livox Mid-360 input in phase 1.
4. Support external IMU.
5. Support ARM-based platforms including Khadas VIM3, Nivida TX2, Raspberry Pi 4B(8G RAM).

**Related papers**: 

[FAST-LIO2: Fast Direct LiDAR-inertial Odometry](doc/Fast_LIO_2.pdf)

[FAST-LIO: A Fast, Robust LiDAR-inertial Odometry Package by Tightly-Coupled Iterated Kalman Filter](https://arxiv.org/abs/2010.08196)

**Contributors**

[Wei Xu 徐威](https://github.com/XW-HKU)，[Yixi Cai 蔡逸熙](https://github.com/Ecstasy-EC)，[Dongjiao He 贺东娇](https://github.com/Joanna-HE)，[Fangcheng Zhu 朱方程](https://github.com/zfc-zfc)，[Jiarong Lin 林家荣](https://github.com/ziv-lin)，[Zheng Liu 刘政](https://github.com/Zale-Liu), [Borong Yuan](https://github.com/borongyuan)

<!-- <div align="center">
    <img src="doc/results/HKU_HW.png" width = 49% >
    <img src="doc/results/HKU_MB_001.png" width = 49% >
</div> -->

## 1. Prerequisites
### 1.1 **Ubuntu** and temporary **ROS 1** regression dependencies
**Ubuntu >= 16.04**

For **Ubuntu 18.04 or higher**, the **default** PCL and Eigen is enough for FAST-LIO to work normally.

The build requires **CMake >= 3.13** and a compiler with **C++17** support.
Ubuntu 16.04 is usable only with a toolchain meeting those minimum versions;
its distribution defaults are not sufficient.

ROS >= Melodic is required only for the temporary ROS 1 regression node, not
for the pure input-core build.
[ROS Installation](http://wiki.ros.org/ROS/Installation)

### 1.2. **PCL && Eigen**
PCL    >= 1.8,   Follow [PCL Installation](http://www.pointclouds.org/downloads/linux.html).

Eigen  >= 3.3.4, Follow [Eigen Installation](http://eigen.tuxfamily.org/index.php?title=Main_Page).

### 1.3. **livox_ros_driver**
Follow [livox_ros_driver Installation](https://github.com/Livox-SDK/livox_ros_driver).

*Remarks:*
- The temporary ROS 1 regression node requires **livox_ros_driver** and its `CustomMsg`; the pure C++17 input-core build does not.
- How to source? The easiest way is add the line ``` source $Livox_ros_driver_dir$/devel/setup.bash ``` to the end of file ``` ~/.bashrc ```, where ``` $Livox_ros_driver_dir$ ``` is the directory of the livox ros driver workspace (should be the ``` ws_livox ``` directory if you completely followed the livox official document).

### 1.4 ROS 2 Humble and livox_ros_driver2

The tested ROS 2 entry uses Humble, rclcpp 16.0.19,
livox_ros_driver2 1.2.6, and Livox-SDK2 v1.3.1. Driver2 must be built and
sourced before configuring `fast_lio_ros2`; its process and lifecycle remain
outside this package. CycloneDDS 1.3.4 and Fast DDS 6.2.10 were both exercised,
but other ROS 2 distributions and RMW versions are not claimed as tested.


## 2. Build
If you want to use docker conatiner to run fastlio2, please install the docker on you machine.
Follow [Docker Installation](https://docs.docker.com/engine/install/ubuntu/).
### 2.1 Docker Container
User can create a new script with anyname by the following command in linux:
```
touch <your_custom_name>.sh
```
Place the following code inside the ``` <your_custom_name>.sh ``` script.
```
#!/bin/bash
mkdir docker_ws
# Script to run ROS Kinetic with GUI support in Docker

# Allow X server to be accessed from the local machine
xhost +local:

# Container name
CONTAINER_NAME="fastlio2"

# Run the Docker container
docker run -itd \
  --name=$CONTAINER_NAME \
  --user mars_ugv \
  --network host \
  --ipc=host \
  -v /home/$USER/docker_ws:/home/mars_ugv/docker_ws \
  --privileged \
  --env="QT_X11_NO_MITSHM=1" \
  --volume="/etc/localtime:/etc/localtime:ro" \
  -v /dev/bus/usb:/dev/bus/usb \
  --device=/dev/dri \
  --group-add video \
  -v /tmp/.X11-unix:/tmp/.X11-unix \
  --env="DISPLAY=$DISPLAY" \
  kenny0407/marslab_fastlio2:latest \
  /bin/bash
```
execute the following command to grant execute permissions to the script, making it runnable:
```
sudo chmod +x <your_custom_name>.sh
```
execute the following command to download the image and create the container.
```
./<your_custom_name>.sh
```

*Script explanation:*
- The docker run command provided below creates a container with a tag, using an image from Docker Hub. The download duration for this image can differ depending on the user's network speed.
- This command also establishes a new workspace called ``` docker_ws ```, which serves as a shared folder between the Docker container and the host machine. The Git branch does not distribute the large validation recording. This working tree uses `mid360/20260708_175258/px4_topics/`; copy that directory or another user-provided bag into the shared workspace when validating in Docker.
- Subsequently, a folder with the same name inside the Docker container will receive this file. Users can then easily play the file within Docker.
- In this example, we've shared the network of the host machine with the Docker container. Consequently, if users execute the ``` rostopic list ``` command, they will observe identical output whether they run it on the host machine or inside the Docker container."
### 2.2 Pure C++17 core build

The installed asynchronous runtime and its preprocessing, frontend, internal
IMU, and synchronous mapping implementation can be configured, built and
tested without ROS or Livox:

```bash
cmake -S . -B build/core \
  -DFAST_LIO_BUILD_ROS1=OFF \
  -DBUILD_TESTING=ON \
  -DCMAKE_BUILD_TYPE=Release
cmake --build build/core --parallel
cmake -E chdir build/core ctest --output-on-failure
```

The Phase-6 Release configuration currently registers 29 no-ROS tests with no
disabled entries. They cover public headers, lifecycle/session/fault and
concurrency behavior, the fixed result pool, numerical equivalence, bounded
ikd rebuild/query storage, map/session memory envelopes, fixture hashes, and a
source-tree-external installed consumer. Long memory repetitions remain
serial acceptance tests; a quick `ctest` run should not be described as the
full memory matrix.

The frontend policy defaults are C++ `SensorFrontendConfig` fields and do not
add ROS parameters:

| C++ setting | Meaning | Default | Accepted boundary |
| --- | --- | ---: | --- |
| `max_lidar_frames_including_pending` | LiDAR frames, queued plus pending | 20 | inclusive |
| `max_points_per_frame` | Source points in one LiDAR frame | 80000 | inclusive |
| `max_points_including_pending` | Source points, queued plus pending | 400000 | inclusive |
| `max_imu_samples` | Queued IMU samples | 1000 | inclusive |

`MappingConfig::maximum_published_map_nodes` is another construction-only
boundary. Its accepted range is `80000..500000` and its default is `500000`.
The sum of non-sentinel nodes owned by the published tree, an asynchronous
rebuild candidate, and a detached old tree is limited to twice that value.
`FastLioCore::state()` reports a read-only `MapMemoryStatistics` snapshot.
Capacity detected before mutation is rejected atomically; capacity detected
after a partial map commit latches `TerminalFaultReason::kMapCapacity` and the
session is not reused. This setting does not change the normal FAST-LIO2 map
movement, voxel selection, nearest-neighbor order, or insertion/deletion
algorithm within the accepted domain.

Only the LiDAR frame and total-point limits count pending storage.
Self-synchronization defaults to disabled and the fixed LiDAR-to-IMU offset
defaults to `0.0 s`. The maximum adjacent raw IMU interval is the
non-configurable core policy `0.020001 s`; intervals equal to that value are
valid. The four capacity limits and the IMU interval are conservative core
input policies based on published device rates, not measured high-water marks
or device/message hard limits.

An intrinsically oversized LiDAR frame is rejected. Otherwise, a legal frame
that would exceed the combined LiDAR limits evicts the minimum complete oldest
queued-frame prefix; pending is never evicted. If the frame still cannot fit,
it is rejected atomically. IMU storage may reach the configured maximum; the
next continuous legal sample starts a new frontend epoch and becomes its first
sample. Rejections increment cumulative counters, while an epoch transition
preserves configuration and all cumulative counters.

To install the standalone runtime and compatible input components:

```bash
cmake -S . -B build/core \
  -DFAST_LIO_BUILD_ROS1=OFF \
  -DBUILD_TESTING=OFF \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX=<FAST_LIO_CORE_INSTALL_PREFIX>
cmake --build build/core --target install
```

Consumers use only the installed package and public target:

```cmake
find_package(fast_lio CONFIG REQUIRED)
add_executable(my_fast_lio_consumer main.cpp)
target_link_libraries(my_fast_lio_consumer PRIVATE fast_lio::core)
```

`FastLioCore` is single-use: register both callbacks while Created, call
`start()`, submit `Mid360Frame` and native-unit `ImuSample` values, then call
`stop()`. Result and event callbacks run synchronously on the one core worker
thread and must not block, throw, or re-enter lifecycle/input APIs. A consumer
must move each `FrameResultLease` into its own bounded queue; when that queue is
full, drop the oldest lease before inserting the newest. Releasing a lease
returns its slot, including after the core is destroyed. The core owns exactly
`Q+2` slots; if all are leased it drops only the current eligible result,
increments `pool_exhausted_frame_results`, and never waits or expands the pool.
Invalid construction configuration throws `std::invalid_argument`; a startup
resource failure is returned as `StartStatus::kResourceFailure` while the
instance remains retryable only if it is still Created. The push boundary
rejects non-finite IMU timestamps/payload values, a non-finite LiDAR frame
timestamp, and intrinsically oversized LiDAR frames with
`InputStatus::kRejected`. It does not scan every `Mid360Point::x/y/z` value;
acceptance transfers ownership and confirms only the documented push-time
checks. Point payload eligibility remains subject to preprocessing and
downstream proofs, whose failure can later latch a terminal fault. A callback
exception latches a terminal callback fault and no callback is retried.

The complete source-tree-external example in
[`test/install_consumer/`](test/install_consumer/) is built and run against an
installation with both `BUILD_TESTING=ON` and `OFF`. It demonstrates
configuration, callbacks, start/stop, native `g`/`rad/s` input, drop-oldest
caller queues, events, multiple instances, concurrent start, terminal state,
and lease release without including private headers.

`fast_lio::core_preprocess` and `fast_lio::core_frontend` remain available for
compatible low-level consumers. The public shared runtime hides the internal
IKFoM, ikd-Tree, `MappingEngine`, test access, and ROS symbols while carrying
their final link dependency closure. The current
`core_frontend` implements raw LiDAR/IMU intake, finite-value validation,
one-time deferred LiDAR preprocessing, fixed and automatic time correction,
the three scan-end branches, exclusive measurement grouping, the four capacity
limits, raw-time rollback/gap detection, D2-2 IMU trimming, and input-driven
frontend epochs. A ready attempt moves one LiDAR cloud and the ordered
corrected-IMU prefix whose timestamps are less than or equal to the scan end;
not-ready attempts retain pending/early input, and the first future IMU remains
queued. These are the only two frontend measurement states; processor faults
remain in the separate internal processor result. With self-synchronization
disabled, the preserved diagnostic is
reported only when an earlier queued/pending LiDAR and queued IMU exist and
the current raw LiDAR/latest-corrected-IMU difference is strictly greater than
`10 s`. One preprocessing duration is measured per promoted frame and is
returned only with that frame's ready group.

Within one LiDAR push, priority is intrinsic rejection, raw rollback,
self-synchronization establishment, then old-epoch dynamic capacity. Within one
IMU push, priority is non-finite rejection, raw rollback, raw gap, then
capacity. Frontend epochs do not reset the IMU processor, EKF, or map. Task 3.4
has verified the actual four-line configuration by warming each feature scan
line with 80000 points, reaching 400000 queued-plus-pending points, 20 frames,
one pending frame and a 1000-value IMU group, then running 10000 ordinary
frames. Every observed reusable preprocessing capacity stayed equal to its
warm snapshot, while frontend logical high-water marks stopped increasing and
each ready group left no retained input.

The private frontend observer and its testable library exist only when tests
are enabled; they expose value snapshots only and neither is installed or
exported. This evidence is limited to the tested four-line configuration and
frontend-owned reusable scratch. It does not cover other `scan_lines`
configurations, caller-owned or transferred containers, downstream maps/PCD,
process RSS, or total allocation counts.

Tasks 4.1 through 4.4 build and validate the internal `fast_lio_core_imu` archive from
separate initialization and propagation translation units. Its ROS-free `ImuProcessor`
starts with the confirmed deterministic means, covariances, empty pose cache,
identity rotation, zero translation, and explicitly absent previous-IMU and
previous-end anchors. Initialization computes and validates a complete
candidate before committing processor and EKF state. The tenth effective IMU
raises the initialization count above ten but its group still returns
`initializing`, with a one-shot initialization-completed flag; only a later
group may return `propagated_to_end`. Fault and initializing results carry no
processed end time, and the processor exposes no runtime reset or recovery API.

Grouped integration reads corrected IMU timestamps, and its point-cloud and
pose values no longer depend on generated ROS message types. Adjacent-sample
averaging, the four process-noise blocks, segment and exact frame-end
prediction, stable point ordering, and backward compensation now run in a
validated candidate. A single current IMU may pair with the retained sample,
zero-duration intervals are valid, and an empty cloud still propagates. The
processor commits EKF state, output, and both anchors only after the complete
candidate succeeds; invalid intervals and late numerical faults return
`fault` without a processed end time or partial caller mutation.

The processor capacity test warms the maximum accepted frontend transfer:
1000 IMU samples, all integrated, produce 1001 retained poses and an
80000-point output scratch. It then processes 10000 ordinary groups while the
pose and point-buffer capacities remain exactly equal to the warm snapshot and
their logical high-water marks do not increase. This claim covers only those
processor-owned buffers on the specified path; it does not cover caller-owned
or moved output containers, RSS, or total allocation counts.

The production ROS 1 node now maps its existing parameters into the core
frontend and `MappingEngine` configurations and uses the IMU adapter plus
frontend coordinator. This mapping does not add ROS parameters: the four inclusive
limits remain 20 queued-plus-pending LiDAR frames, 80000 source points per
frame, 400000 queued-plus-pending source points and 1000 queued IMU samples.
After each `spinOnce()`, pending frontend events are reduced before another
measurement is fetched. The first ready group only establishes the first LiDAR
reference time and is skipped; processing starts with the second group.
Coordinator durable and pending fields are private; the node and tests can
only read a durable value snapshot, and pending observations remain accessible
only to the production coordination functions.
`MappingEngine` owns the IMU processor and must prove an end time exactly equal
to the submitted LiDAR end before downsampling or matching. The ROS coordinator
only checks that the returned proof belongs to the submitted group and epoch.
Runtime epoch discontinuities, input rejection or eviction, mapping faults and
invalid proof identity latch a restart-required state; no production
reset/recovery path is exposed. The old input queues, synchronization function,
locks, old IMU processor, node-owned EKF/map and matching globals are no longer
present.

The existing `ros1_frontend_pipeline_test` xUnit constructs ROS timestamps
from integer seconds/nanoseconds and sends synthetic Livox/IMU messages through
both production adapters, the real frontend, synchronous mapping core, and the
production coordinator. It covers first-group skip, initialization, verified
propagation and mapping proof, D2 capacity/epoch events, same-spin `X > F`,
startup self-sync, runtime fault latching and invalid proof identity.
Compile-time checks keep reset/resume/recovery APIs absent. Dedicated no-ROS
mapping tests additionally replay coordinate transforms, four downsampling
boundaries, local-map movement, five-neighbor point-to-plane matching, complete
IEKF `x/P`, map insertion and current-frame covariance. These deterministic
tests do not establish real-data localization or map-quality equivalence.

`Pose6D.msg` remains part of the ROS 1 interface. The initialization, complete
state and capacity snapshot helpers are build-tree-only, return values rather
than mutable storage, and are not installed; the narrow missing-anchor injector
is also test-only. Five IKFoM header helpers are now `inline` so the internal
archive and multiple test translation units link without ODR violations.
When tests are enabled, the production mapping archive remains free of
`FAST_LIO_MAPPING_ENGINE_TESTING`; only `mapping_engine_test` links the
separate testable mapping archive whose translation units share that macro.
ROS libraries, combination tests, and the node continue to use the production
archive.

The standalone no-ROS install exports `fast_lio::core`,
`fast_lio::core_preprocess`, and `fast_lio::core_frontend`. It does not install
or export `fast_lio_core_imu`, either mapping archive, their internal headers,
the ROS node, adapters, frontend coordinator, IKFoM, ikd-Tree, or test access.
ROS 1 still uses its synchronous internal `MappingEngine` regression path; it
has not been migrated to this asynchronous callback API. The independent ROS 2
adapter consumes the installed asynchronous core and does not replace or
retire that ROS 1 path. Sanitizer, Helgrind, deterministic long-run, and one
no-ground-truth Mid-360 recording do not prove TSan data-race freedom,
72-hour stability, cross-scene accuracy, or a process-wide memory bound. The
current install consumer and ELF symbol scan validate this build's source and
link contract; they do not establish cross-release binary ABI compatibility.

### 2.3 ROS 2 adapter build

The ROS 2 package is a separate ament consumer. First install the ROS-free
core to an external prefix, then source ROS 2 Humble and a built
`livox_ros_driver2` workspace before invoking colcon:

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

source <ros2-humble-setup>/setup.bash
source <livox-driver2-workspace>/install/setup.bash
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

The package rejects a core prefix or public include path inside the FAST-LIO
source tree. Its graph, 32 parameters, QoS, bounded queue/fault behavior,
Path/PCD/log policy, installed resources, tested versions, and evidence limits
are documented in the
[ROS 2 package contract](ros2/fast_lio_ros2/README.md).

### 2.4 Temporary ROS 1 regression build

Clone the repository and build the current ROS 1 regression node with catkin:

```
    cd ~/$A_ROS_DIR$/src
    git clone <THIS_REPOSITORY_URL> FAST_LIO
    cd FAST_LIO
    cd ../..
    catkin_make -DCMAKE_BUILD_TYPE=Release
    source devel/setup.bash
```
- ikd-Tree is tracked directly in this repository; no submodule initialization is required.
- Remember to source `livox_ros_driver` before configuring or building the ROS 1 target.
- This ROS 1 node is a regression entry for the current refactor; it is not the final middleware boundary.
- If you want to use a custom build of PCL, add the following line to ~/.bashrc
```export PCL_ROOT={CUSTOM_PCL_PATH}```

Run the ROS/catkin regression suite and inspect its xUnit summary with:

```bash
catkin_make run_tests
catkin_test_results --all build/test_results
```

The current suite reports eight test cases. With
`CATKIN_ENABLE_TESTING=OFF`, no project test executable or xUnit entry is
generated. `catkin_make install` installs the node, two core archives, public
core headers, config, launch and RViz resources; the internal mapping archive
and its headers are not installed. The deterministic combination cases remain
inside the existing `ros1_frontend_pipeline_test`, while
`runtime_paths_test` first runs the zero-argument runtime-path binary and then
the final ROS 1 interface guard in the same catkin devel environment; neither
adds a ninth result. The guard keeps the canonical manifest and SHA inventory
byte-frozen while checking 32 parameters, 8 topics, protected resources/logs/
files/TF/message behavior and the exact install/export plan. It covers explicit
and template-deduced ROS graph calls, `/path` startup metadata/history,
the current covariance mapping, exact IKFoM quaternion coefficients, both
protected point-cloud conversions and both binary PCD writers. It is
deliberately strict source/build checking, not a compiler AST or
runtime-equivalence test.

## 3. Run the Mid-360 ROS 2 entry

Start Driver2 outside this package so that `/livox/lidar` carries
`livox_ros_driver2/msg/CustomMsg` and `/livox/imu` carries
`sensor_msgs/msg/Imu`. Then use only installed environments and resources:

```bash
source <ros2-humble-setup>/setup.bash
source <livox-driver2-workspace>/install/setup.bash
source <fast-lio-ros2-workspace>/install/ros2/setup.bash
ros2 launch fast_lio_ros2 mapping_mid360.launch.py rviz:=true
```

Use `rviz:=false` for the node alone. Output defaults to
`$ROS_HOME/fast_lio`, or `<current-working-directory>/fast_lio` when
`ROS_HOME` is unset. ROS 2 rejects `pcd_save/interval=-1`; its default is 50
and its accepted range is `[1,100]`. Full usage and fault/memory boundaries are
in the [package README](ros2/fast_lio_ros2/README.md#队列故障与内存边界).

In the final Phase-6 CycloneDDS run, the installed node completed a 60-second
warmup and 600-second evaluation with 3000 samples and 130 cold session
replacements. RSS/PSS P99 were `40976/34117 KiB`; their 95% slope upper bounds
were `41.60/41.88 KiB/min`. These figures describe only the tested host,
dependencies, input driver and RMW. Driver2, DDS internals, other processes,
total output-disk use and untested RMW/distributions are outside this bound.

## 4. Run the Mid-360 ROS 1 regression entry

The current node accepts only `livox_ros_driver/CustomMsg`. Configure the
Mid-360 LiDAR/IMU topics, extrinsics and synchronization settings in
`config/mid360.yaml`, then start a Livox driver that publishes `CustomMsg`.
Make sure the IMU and LiDAR are synchronized; enable the existing software
time synchronization only when external synchronization is unavailable.

If the extrinsics are known, keep `mapping/extrinsic_est_en` disabled and set
`mapping/extrinsic_T` and `mapping/extrinsic_R` to the LiDAR pose in the IMU
body frame.

```bash
cd ~/$FAST_LIO_ROS_DIR$
source devel/setup.bash
roslaunch fast_lio mapping_mid360.launch
```

Run without RViz when only the node is required:

```bash
roslaunch fast_lio mapping_mid360.launch rviz:=false
```

### 4.1 PCD file save

Set `pcd_save/pcd_save_en` in `config/mid360.yaml` to `true`. All scans in the
global frame are accumulated and written under `<output-root>/PCD/` when the
node terminates. Set `common/output_directory` to choose the output root. An
empty value uses `$ROS_HOME/fast_lio`; if `ROS_HOME` is unset, it uses
`<cwd>/fast_lio`. Runtime logs use the sibling `<output-root>/Log/` directory.
The confirmed D2-9 difference removes the old empty `imu.txt`: neither the
core nor the ROS 1 boundary creates that file. D3-11 is the only additional
user-visible output difference: each Odometry now carries the current
post-update covariance instead of the legacy one-frame-late value; its mapping
formula, pose, TF, topic, message type and frames are unchanged. The interface
guard checks the remaining parameter, topic, published-data, TF, selected
log-trigger, runtime-file, message and install surfaces, including each PCD
name/path, trigger and binary writer. This is an interface and build guard, not
evidence of runtime numerical or end-to-end equivalence.
Long runs can consume substantial memory when the interval is `-1`.

*Tips for pcl_viewer:*
- change what to visualize/color by pressing keyboard 1,2,3,4,5 when pcl_viewer is running. 
```
    1 is all random
    2 is X values
    3 is Y values
    4 is Z values
    5 is intensity
```

## 5. Validation data

This working tree contains a user-provided ROS 2 Mid-360 recording under
`mid360/20260708_175258/px4_topics/`. On 2026-08-01 it completed an independent
87.54-second, 1.0× replay through the installed ROS 2 production node: all
874 LiDAR frames and 17479 IMU samples were accepted, producing 871 Odometry,
871 registered clouds, 871 body clouds, and 18 PCD segments with 2620696
finite points. State, trajectory, covariance, and cloud payloads matched the
frozen reference. The earlier ROS 1 replay method, hashes, timing, map review,
and evidence limits are recorded in
[the archived Mid-360 real-recording validation](重构文档/重构执行文档/归档/Mid-360真实录包验证.md).
The large recording is not an automated fixture and may not be present in a
fresh clone.

Phase-1 regression coverage uses 14 hashed CSV files under
`test/data/mid360_preprocessor/`.
The original default/feature input and expected-output files were fixed by
baseline commit `5a10f0d4e91aecabb1f37f171eddbb9f6220ce69`;
the directed edge, wire, small-plane and plane-interruption fixtures were added
during review closure. The suite also includes ROS 1 adapter, runtime-path and
no-input startup/shutdown tests. Neither these deterministic checks nor the
single real recording establish quantitative real-world localization accuracy
or long-duration stability.

## 6. Upstream historical UAV demonstration

The following upstream demonstration used a Livox Avia. It is retained as
project history and does not indicate that this refactored branch accepts Avia
input. The small-scale quadrotor used a DJI Manifold 2-C onboard computer with
an Intel i7-8550U CPU and 8 GB RAM.

The main structure of this UAV is 3d printed (Aluminum or PLA), the .stl file will be open-sourced in the future.

<div align="center">
    <img src="doc/uav01.jpg" width=40.5% >
    <img src="doc/uav_system.png" width=57% >
</div>

## 7. Acknowledgments

Thanks for LOAM(J. Zhang and S. Singh. LOAM: Lidar Odometry and Mapping in Real-time), [Livox_Mapping](https://github.com/Livox-SDK/livox_mapping), [LINS](https://github.com/ChaoqinRobotics/LINS---LiDAR-inertial-SLAM) and [Loam_Livox](https://github.com/hku-mars/loam_livox).
