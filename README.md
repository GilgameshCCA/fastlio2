# FAST-LIO — Mid-360 重构分支

当前生产输入只支持 Livox Mid-360。仓库根目录提供不依赖 ROS、catkin 或
Livox 消息类型的 C++17 核心；`ros2/fast_lio_ros2` 是只消费安装后
`fast_lio::core` 的独立 ROS 2 Humble 适配包，输入为
`livox_ros_driver2/msg/CustomMsg` 和 `sensor_msgs/msg/Imu`。七期已退役
ROS 1 生产入口、catkin 构建面及其专属资源和测试；冻结的 ROS 1 源只作为
第五期迁移证据从历史 Git 对象读取，不是可运行入口。

分期重构保留了 FAST-LIO2 的 IEKF、IMU 处理、局部地图和 ikd-Tree 算法，
并逐步建立 ROS-free 输入前端、同步映射内核、安装后异步公开核心、ROS 2
薄适配层，以及地图、结果交接、Path、PCD、状态和 timing 输出的有界契约。
当前根 CMake 默认只构建、测试和安装纯核心；ROS 2 包必须通过仓库外安装
前缀消费核心。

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
代表定量定位精度、闭环精度、跨场景长期稳定性或完整端到端等价。验证证据见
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

第七期实现检查点为 `8ed7fdcf06d72ed8a3601b7f4396891d72e35eac`，主题为
`refactor(phase7): retire ROS 1 build surface`。ROS 1 退役范围、冻结迁移
证据、精简的 3 项核心与 4 项 ROS 2 验收、完整 diff 审查和归档记录见
[七期开发任务](重构文档/重构执行文档/归档/七期开发任务.md)。工程实现、
自动验收和 Agent 审查已完成；CCA 人工审查/接受状态单独记录，不由该
里程碑代替。

七期后的安全整改由提交 `99fef5c5ab574d3ad169de71a69eec878794ed92`
完成。2026-08-04 又用真实 Mid-360 录包完成三轮核心与安装后 ROS 2 配对
回放：每轮 874 帧 LiDAR、17479 帧 IMU 和 871 个结果均闭合。用户一次性
接受本轮性能波动；今后三轮 P95 的算术平均值必须 `<= 6.75 ms`，既有
P99、CPU、吞吐量和功能门槛不变。修复、复验、例外边界和交付记录见
[七期后的审查和修复](重构文档/重构执行文档/归档/七期后的审查和修复.md)。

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
### 1.1 **Ubuntu** and compiler
**Ubuntu >= 16.04**

For **Ubuntu 18.04 or higher**, the **default** PCL and Eigen is enough for FAST-LIO to work normally.

The build requires **CMake >= 3.13** and a compiler with **C++17** support.
Ubuntu 16.04 is usable only with a toolchain meeting those minimum versions;
its distribution defaults are not sufficient.

### 1.2. **PCL && Eigen**
PCL    >= 1.8,   Follow [PCL Installation](http://www.pointclouds.org/downloads/linux.html).

Eigen  >= 3.3.4, Follow [Eigen Installation](http://eigen.tuxfamily.org/index.php?title=Main_Page).

### 1.3 ROS 2 Humble and livox_ros_driver2

The tested ROS 2 entry uses Humble, rclcpp 16.0.19,
livox_ros_driver2 1.2.6, and Livox-SDK2 v1.3.1. Driver2 must be built and
sourced before configuring `fast_lio_ros2`; its process and lifecycle remain
outside this package. CycloneDDS 1.3.4 and Fast DDS 6.2.10 were both exercised,
but other ROS 2 distributions and RMW versions are not claimed as tested.


## 2. Build

### 2.1 Pure C++17 core build

The installed asynchronous runtime and its preprocessing, frontend, internal
IMU, and synchronous mapping implementation can be configured, built and
tested without ROS or Livox:

```bash
cmake -S . -B build/core \
  -DBUILD_TESTING=ON \
  -DCMAKE_BUILD_TYPE=Release
cmake --build build/core --parallel 2
cmake -E chdir build/core ctest --output-on-failure
```

The Phase-6 Release configuration registered 29 no-ROS tests with no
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
  -DBUILD_TESTING=OFF \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX=<FAST_LIO_CORE_INSTALL_PREFIX>
cmake --build build/core --target install --parallel 2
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

The standalone no-ROS install exports `fast_lio::core`,
`fast_lio::core_preprocess`, and `fast_lio::core_frontend`. It does not install
or export `fast_lio_core_imu`, either mapping archive, their internal headers,
the ROS 2 adapter, IKFoM, ikd-Tree, or test access. The independent ROS 2
adapter consumes the installed asynchronous core. Sanitizer, Helgrind,
deterministic long-run, and one no-ground-truth Mid-360 recording do not prove
TSan data-race freedom, cross-scene accuracy, long-duration stability, or a
process-wide memory bound. The
current install consumer and ELF symbol scan validate this build's source and
link contract; they do not establish cross-release binary ABI compatibility.

### 2.2 ROS 2 adapter build

The ROS 2 package is a separate ament consumer. First install the ROS-free
core to an external prefix, then source ROS 2 Humble and a built
`livox_ros_driver2` workspace before invoking colcon:

```bash
export FAST_LIO_CORE_PREFIX=<absolute-core-install-prefix>
cmake -S . -B build/core \
  -DBUILD_TESTING=ON \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX="${FAST_LIO_CORE_PREFIX}"
cmake --build build/core --parallel 2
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

核心与 ROS 2 consumer 必须在兼容的编译器、C++ runtime 和 PCL 环境中构建；
不要混用由不同 PCL ABI 或 sysroot 产生的核心前缀。15 GiB、无 swap 的七期
验收宿主使用并行度 2，避免模板密集编译触发系统 OOM。

The package rejects a core prefix or public include path inside the FAST-LIO
source tree. Its graph, 32 parameters, QoS, bounded queue/fault behavior,
Path/PCD/log policy, installed resources, tested versions, and evidence limits
are documented in the
[ROS 2 package contract](ros2/fast_lio_ros2/README.md).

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

### 3.1 PCD file save

Set `pcd_save/pcd_save_en` in
`ros2/fast_lio_ros2/config/mid360.yaml` to `true` and choose a bounded
`pcd_save/interval` in `[1,100]` (default 50). Segments are written under
`<output-root>/PCD/`; runtime logs use the sibling `<output-root>/Log/`.

## 4. Validation data

This working tree contains a user-provided ROS 2 Mid-360 recording under
`mid360/20260708_175258/px4_topics/`. On 2026-08-01 it completed an independent
87.54-second, 1.0× replay through the installed ROS 2 production node: all
874 LiDAR frames and 17479 IMU samples were accepted, producing 871 Odometry,
871 registered clouds, 871 body clouds, and 18 PCD segments with 2620696
finite points. State, trajectory, covariance, and cloud payloads matched the
frozen reference. Earlier replay methods, hashes, timing, map review, and
evidence limits are recorded in
[the archived Mid-360 real-recording validation](重构文档/重构执行文档/归档/Mid-360真实录包验证.md).
The large recording is not an automated fixture and may not be present in a
fresh clone.

On 2026-08-04, the same recording was replayed three times through both the
public-core oracle and the installed ROS 2 node. All functional counts and
numerical comparisons passed; the three node P95 values averaged
`6.035255 ms`. The saved run exceeded the older P95 and P99 gates, and the
user accepted that fluctuation for this delivery only. Future regressions
require the arithmetic mean of three P95 values to be `<= 6.75 ms`; the
existing P99, CPU, throughput, and functional gates remain in force. This
single recording still provides no independent positioning ground truth or
cross-scene evidence.

Phase-1 regression coverage uses 14 hashed CSV files under
`test/data/mid360_preprocessor/`.
The original default/feature input and expected-output files were fixed by
baseline commit `5a10f0d4e91aecabb1f37f171eddbb9f6220ce69`;
the directed edge, wire, small-plane and plane-interruption fixtures were added
during review closure. Current Phase-7 acceptance keeps only the three core and
four ROS 2 tests listed in the archived task document. Neither these
deterministic checks nor the single real recording establish quantitative
real-world localization accuracy or long-duration stability.

## 5. Upstream historical UAV demonstration

The following upstream demonstration used a Livox Avia. It is retained as
project history and does not indicate that this refactored branch accepts Avia
input. The small-scale quadrotor used a DJI Manifold 2-C onboard computer with
an Intel i7-8550U CPU and 8 GB RAM.

The main structure of this UAV is 3d printed (Aluminum or PLA), the .stl file will be open-sourced in the future.

<div align="center">
    <img src="doc/uav01.jpg" width=40.5% >
    <img src="doc/uav_system.png" width=57% >
</div>

## 6. Acknowledgments

Thanks for LOAM(J. Zhang and S. Singh. LOAM: Lidar Odometry and Mapping in Real-time), [Livox_Mapping](https://github.com/Livox-SDK/livox_mapping), [LINS](https://github.com/ChaoqinRobotics/LINS---LiDAR-inertial-SLAM) and [Loam_Livox](https://github.com/hku-mars/loam_livox).
