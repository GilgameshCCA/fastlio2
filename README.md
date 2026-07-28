# FAST-LIO — Mid-360 一期重构分支

当前生产输入只支持 Livox Mid-360 的
`livox_ros_driver/CustomMsg`。一期已经提取不依赖 ROS、catkin 或 Livox
消息类型的 C++17 预处理核心，并保留 ROS 1 节点作为临时回归入口；
ROS 2、完整 FAST-LIO2 核心库和 IMU/同步解耦尚未实现。

一期最后代码提交为
`3ad1f98027316fd3a5b05f2bff11351b799d404e`，完整一期交付由 annotated tag
`phase1-final` 唯一标识；首次归档提交 `0b54e9061e1f7672e6bacab52547b99bbb64e5d9`
只作为历史检查点保留。当前没有真实 Mid-360 数据，因此验收结论只覆盖模块、
构建、适配、安装和无输入启停，不代表真实场景定位精度或完整端到端等价。详细状态见
[一期重构任务](重构文档/重构执行文档/归档/一期重构任务.md)，简要说明见
[一期完成内容总结](重构文档/重构执行文档/重构已完成内容总结.md)。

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
for the pure preprocessing-core build.
[ROS Installation](http://wiki.ros.org/ROS/Installation)

### 1.2. **PCL && Eigen**
PCL    >= 1.8,   Follow [PCL Installation](http://www.pointclouds.org/downloads/linux.html).

Eigen  >= 3.3.4, Follow [Eigen Installation](http://eigen.tuxfamily.org/index.php?title=Main_Page).

### 1.3. **livox_ros_driver**
Follow [livox_ros_driver Installation](https://github.com/Livox-SDK/livox_ros_driver).

*Remarks:*
- The temporary ROS 1 regression node requires **livox_ros_driver** and its `CustomMsg`; the pure C++17 preprocessing-core build does not.
- How to source? The easiest way is add the line ``` source $Livox_ros_driver_dir$/devel/setup.bash ``` to the end of file ``` ~/.bashrc ```, where ``` $Livox_ros_driver_dir$ ``` is the directory of the livox ros driver workspace (should be the ``` ws_livox ``` directory if you completely followed the livox official document).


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
- This command also establishes a new workspace called ``` docker_ws ```, which serves as a shared folder between the Docker container and the host machine. This branch does not bundle a verified real Mid-360 rosbag; place any user-provided input data in the shared workspace.
- Subsequently, a folder with the same name inside the Docker container will receive this file. Users can then easily play the file within Docker.
- In this example, we've shared the network of the host machine with the Docker container. Consequently, if users execute the ``` rostopic list ``` command, they will observe identical output whether they run it on the host machine or inside the Docker container."
### 2.2 Pure C++17 preprocessing core

The preprocessing core can be configured, built and tested without ROS or Livox:

```bash
cmake -S . -B build/core \
  -DFAST_LIO_BUILD_ROS1=OFF \
  -DBUILD_TESTING=ON \
  -DCMAKE_BUILD_TYPE=Release
cmake --build build/core --target mid360_preprocessor_test
cmake -E chdir build/core ctest --output-on-failure
```

To install the standalone preprocessing core:

```bash
cmake -S . -B build/core \
  -DFAST_LIO_BUILD_ROS1=OFF \
  -DBUILD_TESTING=OFF \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX=<FAST_LIO_CORE_INSTALL_PREFIX>
cmake --build build/core --target install
```

Consumers can then use `find_package(fast_lio CONFIG REQUIRED)` and link
`fast_lio::core_preprocess`. This package exports only the Mid-360
preprocessing core; it does not export the ROS node or a complete FAST-LIO2
algorithm API.

### 2.3 Temporary ROS 1 regression build

Clone the repository and build the current ROS 1 regression node with catkin:

```
    cd ~/$A_ROS_DIR$/src
    git clone <THIS_REPOSITORY_URL> FAST_LIO
    cd FAST_LIO
    git submodule update --init
    cd ../..
    catkin_make -DCMAKE_BUILD_TYPE=Release
    source devel/setup.bash
```
- Remember to source `livox_ros_driver` before configuring or building the ROS 1 target.
- This ROS 1 node is a regression entry for the current refactor; it is not the final middleware boundary.
- If you want to use a custom build of PCL, add the following line to ~/.bashrc
```export PCL_ROOT={CUSTOM_PCL_PATH}```

Run the ROS/catkin regression suite and inspect its xUnit summary with:

```bash
catkin_make run_tests
catkin_test_results --all build/test_results
```

The current suite reports four test cases. With
`CATKIN_ENABLE_TESTING=OFF`, no test target is built. `catkin_make install`
installs the node, core archive, public core headers, config, launch and RViz
resources.

## 3. Run the Mid-360 ROS 1 regression entry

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

### 3.1 PCD file save

Set `pcd_save/pcd_save_en` in `config/mid360.yaml` to `true`. All scans in the
global frame are accumulated and written under `<output-root>/PCD/` when the
node terminates. Set `common/output_directory` to choose the output root. An
empty value uses `$ROS_HOME/fast_lio`; if `ROS_HOME` is unset, it uses
`<cwd>/fast_lio`. Runtime logs use the sibling `<output-root>/Log/` directory.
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

## 4. Validation data

This branch does not bundle a verified real Mid-360 rosbag. Phase-1 regression
coverage uses 14 hashed CSV files under `test/data/mid360_preprocessor/`.
The original default/feature input and expected-output files were fixed by
baseline commit `5a10f0d4e91aecabb1f37f171eddbb9f6220ce69`;
the directed edge, wire, small-plane and plane-interruption fixtures were added
during review closure. The suite also includes ROS 1 adapter, runtime-path and
no-input startup/shutdown tests. These checks do not establish real-world
localization accuracy.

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

## 6.Acknowledgments

Thanks for LOAM(J. Zhang and S. Singh. LOAM: Lidar Odometry and Mapping in Real-time), [Livox_Mapping](https://github.com/Livox-SDK/livox_mapping), [LINS](https://github.com/ChaoqinRobotics/LINS---LiDAR-inertial-SLAM) and [Loam_Livox](https://github.com/hku-mars/loam_livox).
