// This is an advanced implementation of the algorithm described in the
// following paper:
//   J. Zhang and S. Singh. LOAM: Lidar Odometry and Mapping in Real-time.
//     Robotics: Science and Systems Conference (RSS). Berkeley, CA, July 2014.

// Modifier: Livox               dev@livoxtech.com

// Copyright 2013, Ji Zhang, Carnegie Mellon University
// Further contributions copyright (c) 2016, Southwest Research Institute
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
// 1. Redistributions of source code must retain the above copyright notice,
//    this list of conditions and the following disclaimer.
// 2. Redistributions in binary form must reproduce the above copyright
//    notice, this list of conditions and the following disclaimer in the
//    documentation and/or other materials provided with the distribution.
// 3. Neither the name of the copyright holder nor the names of its
//    contributors may be used to endorse or promote products derived from
//    this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

#include <csignal>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <livox_ros_driver/CustomMsg.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <pcl/io/pcd_io.h>
#include <ros/ros.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/PointCloud2.h>
#include <so3_math.h>
#include <tf/transform_broadcaster.h>

#include "fast_lio/core/sensor_frontend.hpp"
#include "core/mapping_engine.hpp"
#include "ros1/frontend_pipeline.hpp"
#include "ros1/imu_message_adapter.hpp"
#include "ros1/mapping_result_adapter.hpp"
#include "ros1/mid360_message_adapter.hpp"
#include "ros1/runtime_paths.hpp"

namespace {

using Point = fast_lio::core::MappingPointCloudView::Point;
using PointCloud = pcl::PointCloud<Point>;
using StateSnapshot = fast_lio::core::MappingStateSnapshot;
using std::string;
using std::vector;

// Existing ROS/output configuration retained by the adapter.
bool runtime_pos_log = false;
bool pcd_save_en = false;
bool time_sync_en = false;
bool extrinsic_est_en = true;
bool path_en = true;
bool scan_pub_en = false;
bool dense_pub_en = false;
bool scan_body_pub_en = false;
bool flg_exit = false;
double time_diff_lidar_to_imu = 0.0;
int pcd_save_interval = -1;
int pcd_index = 0;
std::string map_file_path;
std::string lid_topic;
std::string imu_topic;
std::vector<double> extrinT(3, 0.0);
std::vector<double> extrinR(9, 0.0);

// One legacy CSV row retained safely beyond the old fixed-array limit.
struct TimingRecord {
  double timestamp_seconds = 0.0;
  double total_seconds = 0.0;
  std::size_t scan_point_count = 0;
  double incremental_seconds = 0.0;
  double search_seconds = 0.0;
  std::size_t deleted_point_count = 0;
  double deletion_seconds = 0.0;
  std::size_t tree_size_before = 0;
  std::size_t tree_size_after = 0;
  double average_total_seconds = 0.0;
  std::size_t inserted_point_count = 0;
  double preprocessing_seconds = 0.0;
};

// Avoids reallocations through the old 720000-row capacity, then grows safely.
inline constexpr std::size_t kLegacyTimingInitialCapacity = 720000;
std::vector<TimingRecord> timing_records;
PointCloud::Ptr pcl_wait_save(new PointCloud());

// ROS-owned state; mapping algorithm state is exclusively in MappingEngine.
nav_msgs::Path path;
geometry_msgs::PoseStamped msg_body_pose;
std::unique_ptr<fast_lio::core::SensorFrontend> p_sensor_frontend;
fast_lio::ros1::EpochCoordinatorState epoch_coordinator;

// Handles the existing process-exit signal without touching core state.
void SigHandle(int sig) {
  flg_exit = true;
  ROS_WARN("catch sig %d", sig);
}

// Converts one row-major fixed rotation into an Eigen matrix.
Eigen::Matrix3d rotationMatrix(
    const std::array<double, 9>& values) {
  Eigen::Matrix3d result;
  result <<
      values[0], values[1], values[2],
      values[3], values[4], values[5],
      values[6], values[7], values[8];
  return result;
}

// Reproduces legacy SO3ToEuler from exact x/y/z/w coefficients.
std::array<double, 3> eulerDegrees(
    const std::array<double, 4>& quaternion) {
  const double x = quaternion[0];
  const double y = quaternion[1];
  const double z = quaternion[2];
  const double w = quaternion[3];
  const double sqw = w * w;
  const double sqx = x * x;
  const double sqy = y * y;
  const double sqz = z * z;
  const double unit = sqx + sqy + sqz + sqw;
  const double test = w * y - z * x;

  Eigen::Vector3d angles;
  if (test > 0.49999 * unit) {
    angles << 2.0 * std::atan2(x, w), M_PI / 2.0, 0.0;
  } else if (test < -0.49999 * unit) {
    angles << -2.0 * std::atan2(x, w), -M_PI / 2.0, 0.0;
  } else {
    angles <<
        std::atan2(
            2.0 * x * w + 2.0 * y * z,
            -sqx - sqy + sqz + sqw),
        std::asin(2.0 * test / unit),
        std::atan2(
            2.0 * z * w + 2.0 * y * x,
            sqx - sqy - sqz + sqw);
  }
  return {
      angles.x() * 57.3,
      angles.y() * 57.3,
      angles.z() * 57.3};
}

// Returns the exact IKFoM orientation coefficients copied by the core.
Eigen::Quaterniond stateQuaternion(const StateSnapshot& state) {
  return Eigen::Quaterniond(
      state.orientation_quaternion[3],
      state.orientation_quaternion[0],
      state.orientation_quaternion[1],
      state.orientation_quaternion[2]);
}

// Writes one three-component fixed value in the legacy stream layout.
void writeVector(
    std::ostream& output,
    const std::array<double, 3>& values) {
  output << values[0] << " " << values[1] << " " << values[2];
}

// Writes one pre/post state line while preserving the existing field order.
void writeStateLog(
    std::ofstream& output,
    double relative_time_seconds,
    const StateSnapshot& state,
    const std::array<double, 3>& body_euler,
    std::size_t point_count,
    bool include_point_count) {
  output << std::setw(20) << relative_time_seconds << " ";
  writeVector(output, body_euler);
  output << " ";
  writeVector(output, state.position);
  output << " ";
  writeVector(
      output,
      eulerDegrees(state.extrinsic_orientation_quaternion));
  output << " ";
  writeVector(output, state.extrinsic_translation);
  output << " ";
  writeVector(output, state.velocity);
  output << " ";
  writeVector(output, state.gyroscope_bias);
  output << " ";
  writeVector(output, state.accelerometer_bias);
  output << " ";
  writeVector(output, state.gravity);
  if (include_point_count) {
    output << " " << point_count;
  }
  output << std::endl;
}

// Appends the existing plain-text pose record from an immutable state value.
void dump_lio_state_to_log(
    FILE* fp,
    double relative_time_seconds,
    const StateSnapshot& state) {
  if (fp == nullptr) {
    return;
  }
  const Eigen::Vector3d rotation_log = Log(rotationMatrix(state.rotation));
  std::fprintf(fp, "%lf ", relative_time_seconds);
  std::fprintf(
      fp,
      "%lf %lf %lf ",
      rotation_log(0),
      rotation_log(1),
      rotation_log(2));
  std::fprintf(
      fp,
      "%lf %lf %lf ",
      state.position[0],
      state.position[1],
      state.position[2]);
  std::fprintf(fp, "%lf %lf %lf ", 0.0, 0.0, 0.0);
  std::fprintf(
      fp,
      "%lf %lf %lf ",
      state.velocity[0],
      state.velocity[1],
      state.velocity[2]);
  std::fprintf(fp, "%lf %lf %lf ", 0.0, 0.0, 0.0);
  std::fprintf(
      fp,
      "%lf %lf %lf ",
      state.gyroscope_bias[0],
      state.gyroscope_bias[1],
      state.gyroscope_bias[2]);
  std::fprintf(
      fp,
      "%lf %lf %lf ",
      state.accelerometer_bias[0],
      state.accelerometer_bias[1],
      state.accelerometer_bias[2]);
  std::fprintf(
      fp,
      "%lf %lf %lf ",
      state.gravity[0],
      state.gravity[1],
      state.gravity[2]);
  std::fprintf(fp, "\r\n");
  std::fflush(fp);
}

// Maps one LiDAR frontend result to the existing ROS/stdout diagnostics.
void log_lidar_push_result(
    const fast_lio::core::PushResult& result) {
  if (result.status == fast_lio::core::PushStatus::kRejected) {
    ROS_ERROR("Dropping rejected LiDAR frame");
  } else if (
      result.status ==
      fast_lio::core::PushStatus::kAcceptedWithLidarEviction) {
    ROS_WARN("LiDAR capacity evicted an oldest queued frame");
  }
  if (result.sensor_time_difference_warning.has_value()) {
    const auto& warning = *result.sensor_time_difference_warning;
    std::printf(
        "IMU and LiDAR not Synced, IMU time: %lf, "
        "lidar header time: %lf \n",
        warning.latest_corrected_imu_time_seconds,
        warning.lidar_raw_time_seconds);
  }
  if (!result.reset_reason.has_value()) {
    return;
  }
  if (*result.reset_reason ==
      fast_lio::core::ResetReason::kLidarRawTimeRollback) {
    ROS_ERROR("lidar loop back, start new frontend epoch");
  } else if (
      *result.reset_reason ==
      fast_lio::core::ResetReason::kSelfSyncEstablished) {
    std::printf(
        "Self sync IMU and LiDAR established a new frontend epoch\n");
  }
}

// Maps one IMU frontend result to the existing ROS diagnostics.
void log_imu_push_result(
    const fast_lio::core::PushResult& result) {
  if (result.status == fast_lio::core::PushStatus::kRejected) {
    ROS_WARN("Dropping rejected IMU sample");
  }
  if (!result.reset_reason.has_value()) {
    return;
  }
  switch (*result.reset_reason) {
    case fast_lio::core::ResetReason::kImuRawTimeRollback:
      ROS_WARN("imu loop back, start new frontend epoch");
      break;
    case fast_lio::core::ResetReason::kImuRawTimeGap:
      ROS_WARN("IMU raw-time gap started a new frontend epoch");
      break;
    case fast_lio::core::ResetReason::kImuCapacity:
      ROS_WARN("IMU capacity started a new frontend epoch");
      break;
    default:
      break;
  }
}

// Converts and queues one LiDAR frame; coordination remains in the main loop.
void livox_pcl_cbk(
    const livox_ros_driver::CustomMsg::ConstPtr& msg) {
  fast_lio::core::Mid360Frame frame;
  if (!fast_lio::ros1::convertMid360Message(*msg, frame)) {
    fast_lio::ros1::recordAdapterRejection(epoch_coordinator);
    return;
  }
  const fast_lio::core::PushResult result =
      p_sensor_frontend->pushLidar(std::move(frame));
  fast_lio::ros1::recordFrontendPushResult(
      epoch_coordinator, result);
  log_lidar_push_result(result);
}

// Converts and queues one IMU value; time correction remains in the frontend.
void imu_cbk(const sensor_msgs::Imu::ConstPtr& msg_in) {
  fast_lio::core::ImuSample sample{};
  if (!fast_lio::ros1::convertImuMessage(*msg_in, sample)) {
    fast_lio::ros1::recordAdapterRejection(epoch_coordinator);
    ROS_WARN("Dropping non-finite IMU message");
    return;
  }
  const fast_lio::core::PushResult result =
      p_sensor_frontend->pushImu(sample);
  fast_lio::ros1::recordFrontendPushResult(
      epoch_coordinator, result);
  log_imu_push_result(result);
}

// Copies one state into a ROS pose value without retaining core storage.
template <typename PoseWithCovariance>
void set_posestamp(
    PoseWithCovariance& output,
    const StateSnapshot& state) {
  const Eigen::Quaterniond quaternion = stateQuaternion(state);
  output.pose.position.x = state.position[0];
  output.pose.position.y = state.position[1];
  output.pose.position.z = state.position[2];
  output.pose.orientation.x = quaternion.x();
  output.pose.orientation.y = quaternion.y();
  output.pose.orientation.z = quaternion.z();
  output.pose.orientation.w = quaternion.w();
}

// Publishes current-frame odometry/covariance and the matching TF transform.
void publish_odometry(
    const ros::Publisher& pubOdomAftMapped,
    double lidar_end_time,
    const fast_lio::core::MappingResult& result) {
  pubOdomAftMapped.publish(
      fast_lio::ros1::makeOdometryMessage(
          lidar_end_time, result));
  static tf::TransformBroadcaster broadcaster;
  broadcaster.sendTransform(
      fast_lio::ros1::makeTransformMessage(
          lidar_end_time, result));
}

// Preserves the existing every-tenth-successful-frame path publication gate.
void publish_path(
    const ros::Publisher& pubPath,
    double lidar_end_time,
    const StateSnapshot& state) {
  set_posestamp(msg_body_pose, state);
  msg_body_pose.header.stamp =
      ros::Time().fromSec(lidar_end_time);
  msg_body_pose.header.frame_id = "camera_init";

  static int path_frame_count = 0;
  ++path_frame_count;
  if (path_frame_count % 10 == 0) {
    path.poses.push_back(msg_body_pose);
    pubPath.publish(path);
  }
}

// Publishes world points and preserves existing PCD accumulation/flush rules.
void publish_frame_world(
    const ros::Publisher& pubLaserCloudFull,
    const fast_lio::ros1::RuntimePaths& runtime_paths,
    double lidar_end_time,
    const fast_lio::core::MappingResult& result) {
  if (scan_pub_en) {
    const auto& view = dense_pub_en
        ? result.undistorted_world
        : result.downsampled_world;
    pubLaserCloudFull.publish(
        fast_lio::ros1::makePointCloudMessage(
            lidar_end_time, "camera_init", view));
  }

  if (!pcd_save_en) {
    return;
  }
  fast_lio::ros1::appendPointCloudView(
      result.undistorted_world, *pcl_wait_save);

  static int scan_wait_num = 0;
  ++scan_wait_num;
  if (!pcl_wait_save->empty() &&
      pcd_save_interval > 0 &&
      scan_wait_num >= pcd_save_interval) {
    ++pcd_index;
    const std::string all_points_dir = runtime_paths.pcdFile(
        "scans_" + std::to_string(pcd_index) + ".pcd");
    pcl::PCDWriter pcd_writer;
    if (pcd_writer.writeBinary(
            all_points_dir, *pcl_wait_save) == 0) {
      std::cout
          << "current scan saved to "
          << all_points_dir
          << std::endl;
    } else {
      ROS_ERROR(
          "Failed to save PCD to %s",
          all_points_dir.c_str());
    }
    pcl_wait_save->clear();
    scan_wait_num = 0;
  }
}

// Publishes the already transformed dense cloud in the IMU body frame.
void publish_frame_body(
    const ros::Publisher& pubLaserCloudFullBody,
    double lidar_end_time,
    const fast_lio::core::MappingResult& result) {
  pubLaserCloudFullBody.publish(
      fast_lio::ros1::makePointCloudMessage(
          lidar_end_time,
          "body",
          result.undistorted_imu_body));
}

// Emits one warning for each already occurred invalid measurement callback.
void publish_measurement_diagnostics(
    const fast_lio::core::MappingResult& result) {
  for (std::size_t diagnostic = 0;
       diagnostic <
       result.statistics.no_effective_point_diagnostic_count;
       ++diagnostic) {
    ROS_WARN("No Effective Points! \n");
  }
}

// Copies existing parameters into the validated ROS-free mapping config.
fast_lio::core::MappingConfig makeMappingConfig(
    double filter_size_surf_min,
    double filter_size_map_min,
    double cube_len,
    float detection_range,
    double fov_deg,
    int maximum_iterations,
    double gyroscope_covariance,
    double accelerometer_covariance,
    double gyroscope_bias_covariance,
    double accelerometer_bias_covariance) {
  if (extrinT.size() != 3 || extrinR.size() != 9) {
    throw std::invalid_argument(
        "mapping extrinsic_T/extrinsic_R size is invalid");
  }
  fast_lio::core::MappingConfig config;
  config.scan_voxel_leaf_size = filter_size_surf_min;
  config.map_voxel_leaf_size = filter_size_map_min;
  config.local_map_cube_length = cube_len;
  config.detection_range = detection_range;
  config.field_of_view_degrees = fov_deg;
  config.maximum_iterations = maximum_iterations;
  config.estimate_extrinsics = extrinsic_est_en;
  std::copy(extrinT.begin(), extrinT.end(),
            config.lidar_to_imu_translation.begin());
  std::copy(extrinR.begin(), extrinR.end(),
            config.lidar_to_imu_rotation.begin());
  config.gyroscope_covariance = gyroscope_covariance;
  config.accelerometer_covariance = accelerometer_covariance;
  config.gyroscope_bias_covariance =
      gyroscope_bias_covariance;
  config.accelerometer_bias_covariance =
      accelerometer_bias_covariance;
  return config;
}

}  // namespace

// Runs the ROS 1 adapter and synchronous mapping engine.
int main(int argc, char** argv) {
  ros::init(argc, argv, "laserMapping");
  ros::NodeHandle nh;

  int lidar_type = 1;
  double preprocess_blind = 0.01;
  int preprocess_scan_lines = 16;
  int point_filter_num = 2;
  bool feature_extract_enabled = false;
  string configured_output_directory;
  int NUM_MAX_ITERATIONS = 4;
  double filter_size_corner_min = 0.5;
  double filter_size_surf_min = 0.5;
  double filter_size_map_min = 0.5;
  double cube_len = 200.0;
  float DET_RANGE = 300.0F;
  double fov_deg = 180.0;
  double gyr_cov = 0.1;
  double acc_cov = 0.1;
  double b_gyr_cov = 0.0001;
  double b_acc_cov = 0.0001;

  nh.param<bool>("publish/path_en",path_en, true);
  nh.param<bool>("publish/scan_publish_en",scan_pub_en, true);
  nh.param<bool>("publish/dense_publish_en",dense_pub_en, true);
  nh.param<bool>("publish/scan_bodyframe_pub_en",scan_body_pub_en, true);
  nh.param<int>("max_iteration",NUM_MAX_ITERATIONS,4);
  nh.param<string>("map_file_path",map_file_path,"");
  nh.param<string>("common/lid_topic",lid_topic,"/livox/lidar");
  nh.param<string>("common/imu_topic", imu_topic,"/livox/imu");
  nh.param<bool>("common/time_sync_en", time_sync_en, false);
  nh.param<double>("common/time_offset_lidar_to_imu", time_diff_lidar_to_imu, 0.0);
  nh.param<string>(
      "common/output_directory", configured_output_directory, "");
  nh.param<double>("filter_size_corner",filter_size_corner_min,0.5);
  nh.param<double>("filter_size_surf",filter_size_surf_min,0.5);
  nh.param<double>("filter_size_map",filter_size_map_min,0.5);
  nh.param<double>("cube_side_length",cube_len,200);
  nh.param<float>("mapping/det_range",DET_RANGE,300.f);
  nh.param<double>("mapping/fov_degree",fov_deg,180);
  nh.param<double>("mapping/gyr_cov",gyr_cov,0.1);
  nh.param<double>("mapping/acc_cov",acc_cov,0.1);
  nh.param<double>("mapping/b_gyr_cov",b_gyr_cov,0.0001);
  nh.param<double>("mapping/b_acc_cov",b_acc_cov,0.0001);
  nh.param<double>("preprocess/blind", preprocess_blind, 0.01);
  nh.param<int>("preprocess/lidar_type", lidar_type, 1);
  nh.param<int>("preprocess/scan_line", preprocess_scan_lines, 16);
  nh.param<int>("point_filter_num", point_filter_num, 2);
  nh.param<bool>(
      "feature_extract_enable", feature_extract_enabled, false);
  nh.param<bool>("runtime_pos_log_enable", runtime_pos_log, 0);
  nh.param<bool>("mapping/extrinsic_est_en", extrinsic_est_en, true);
  nh.param<bool>("pcd_save/pcd_save_en", pcd_save_en, false);
  nh.param<int>("pcd_save/interval", pcd_save_interval, -1);
  nh.param<vector<double>>(
      "mapping/extrinsic_T", extrinT, vector<double>());
  nh.param<vector<double>>(
      "mapping/extrinsic_R", extrinR, vector<double>());

  if (lidar_type != 1) {
    ROS_FATAL(
        "Unsupported preprocess/lidar_type=%d; only 1 (Mid-360) is "
        "supported",
        lidar_type);
    return 1;
  }

  try {
    p_sensor_frontend =
        std::make_unique<fast_lio::core::SensorFrontend>(
            fast_lio::ros1::makeSensorFrontendConfig(
                feature_extract_enabled,
                preprocess_scan_lines,
                preprocess_blind,
                point_filter_num,
                time_sync_en,
                time_diff_lidar_to_imu));
  } catch (const std::invalid_argument& error) {
    ROS_FATAL(
        "Invalid Mid-360 preprocessing configuration: %s",
        error.what());
    return 1;
  }

  std::unique_ptr<fast_lio::ros1::RuntimePaths> runtime_paths;
  try {
    runtime_paths =
        std::make_unique<fast_lio::ros1::RuntimePaths>(
            configured_output_directory);
  } catch (const std::runtime_error& error) {
    ROS_FATAL("%s", error.what());
    return 1;
  }
  ROS_INFO(
      "FAST-LIO output directory: %s",
      runtime_paths->rootDirectory().c_str());

  std::unique_ptr<fast_lio::core::MappingEngine> mapping_engine;
  try {
    mapping_engine =
        std::make_unique<fast_lio::core::MappingEngine>(
            makeMappingConfig(
                filter_size_surf_min,
                filter_size_map_min,
                cube_len,
                DET_RANGE,
                fov_deg,
                NUM_MAX_ITERATIONS,
                gyr_cov,
                acc_cov,
                b_gyr_cov,
                b_acc_cov));
  } catch (const std::invalid_argument& error) {
    ROS_FATAL("Invalid mapping configuration: %s", error.what());
    return 1;
  }

  path.header.stamp = ros::Time::now();
  path.header.frame_id = "camera_init";

  FILE* fp = nullptr;
  if (runtime_pos_log) {
    timing_records.reserve(kLegacyTimingInitialCapacity);
    const std::string pos_log_dir =
        runtime_paths->logFile("pos_log.txt");
    fp = std::fopen(pos_log_dir.c_str(), "w");
    if (fp == nullptr) {
      ROS_FATAL(
          "Cannot open runtime position log '%s'",
          pos_log_dir.c_str());
      return 1;
    }
  }

  std::ofstream fout_pre;
  std::ofstream fout_out;
  std::ofstream fout_dbg;
  fout_pre.open(
      runtime_paths->logFile("mat_pre.txt"), std::ios::out);
  fout_out.open(
      runtime_paths->logFile("mat_out.txt"), std::ios::out);
  fout_dbg.open(
      runtime_paths->logFile("dbg.txt"), std::ios::out);
  if (!fout_pre || !fout_out || !fout_dbg) {
    ROS_FATAL(
        "Cannot open debug logs under '%s'",
        runtime_paths->rootDirectory().c_str());
    if (fp != nullptr) {
      std::fclose(fp);
    }
    return 1;
  }

  ros::Subscriber sub_pcl =
      nh.subscribe(lid_topic, 200000, livox_pcl_cbk);
  ros::Subscriber sub_imu =
      nh.subscribe(imu_topic, 200000, imu_cbk);
  ros::Publisher pubLaserCloudFull =
      nh.advertise<sensor_msgs::PointCloud2>
          ("/cloud_registered", 100000);
  ros::Publisher pubLaserCloudFull_body =
      nh.advertise<sensor_msgs::PointCloud2>
          ("/cloud_registered_body", 100000);
  ros::Publisher pubLaserCloudEffect =
      nh.advertise<sensor_msgs::PointCloud2>
          ("/cloud_effected", 100000);
  ros::Publisher pubLaserCloudMap =
      nh.advertise<sensor_msgs::PointCloud2>
          ("/Laser_map", 100000);
  ros::Publisher pubOdomAftMapped =
      nh.advertise<nav_msgs::Odometry>
          ("/Odometry", 100000);
  ros::Publisher pubPath =
      nh.advertise<nav_msgs::Path>
          ("/path", 100000);
  (void)sub_pcl;
  (void)sub_imu;
  (void)pubLaserCloudEffect;
  (void)pubLaserCloudMap;
  (void)filter_size_corner_min;

  signal(SIGINT, SigHandle);
  ros::Rate rate(5000);
  bool status = ros::ok();
  bool runtime_fault_latched = false;
  double first_lidar_time = 0.0;
  int frame_num = 0;
  double average_total = 0.0;
  double average_icp = 0.0;
  double average_match = 0.0;
  double average_solve = 0.0;
  double average_model = 0.0;
  std::array<double, 3> legacy_pre_euler{};

  while (status) {
    if (flg_exit) {
      break;
    }
    ros::spinOnce();
    if (fast_lio::ros1::coordinateAfterSpinOnce(
            epoch_coordinator) ==
        fast_lio::ros1::SpinAction::kFaultLatched) {
      ROS_FATAL(
          "Frontend epoch coordination fault latched; restart required");
      runtime_fault_latched = true;
      break;
    }

    fast_lio::core::MeasurementResult measurement_result =
        p_sensor_frontend->tryGetMeasurement();
    const fast_lio::ros1::MeasurementAction measurement_action =
        fast_lio::ros1::coordinateMeasurement(
            epoch_coordinator,
            measurement_result);
    if (measurement_action ==
        fast_lio::ros1::MeasurementAction::kFaultLatched) {
      ROS_FATAL(
          "Frontend measurement fault latched; restart required");
      runtime_fault_latched = true;
      break;
    }
    if (measurement_action !=
        fast_lio::ros1::MeasurementAction::kWait) {
      fast_lio::core::MeasurementGroup &measurement =
          *measurement_result.measurement;
      const double current_preprocessing_duration_seconds =
          measurement_result.preprocessing_duration_seconds
              .value_or(0.0);

      if (measurement_action ==
          fast_lio::ros1::MeasurementAction::kSkipFirst) {
        first_lidar_time =
            *epoch_coordinator.snapshot()
                 .first_lidar_time_seconds;
        continue;
      }

      const double current_lidar_begin_time =
          measurement.lidar_begin_time_seconds;
      const double lidar_end_time =
          measurement.lidar_end_time_seconds;
      fast_lio::core::MappingOutputRequest output_request;
      output_request.undistorted_world =
          (scan_pub_en && dense_pub_en) || pcd_save_en;
      output_request.undistorted_imu_body =
          scan_pub_en && scan_body_pub_en;
      const fast_lio::core::MappingResult process_result =
          mapping_engine->process(
              measurement,
              first_lidar_time,
              output_request);
      const fast_lio::ros1::ProcessAction process_action =
          fast_lio::ros1::coordinateMappingResult(
              epoch_coordinator,
              measurement,
              process_result);
      if (process_action ==
          fast_lio::ros1::ProcessAction::kFaultLatched) {
        publish_measurement_diagnostics(process_result);
        ROS_FATAL(
            "Mapping engine fault latched; restart required");
        runtime_fault_latched = true;
        break;
      }
      if (process_action ==
          fast_lio::ros1::ProcessAction::kInitializingContinue) {
        if (process_result.initialization_completed) {
          ROS_INFO("IMU Initial Done");
        }
        continue;
      }

      if (process_result.status ==
          fast_lio::core::MappingProcessStatus::kEmptyScan ||
          process_result.status ==
          fast_lio::core::MappingProcessStatus::kTooFewPoints) {
        ROS_WARN("No point, skip this scan!\n");
        continue;
      }
      if (process_result.status ==
              fast_lio::core::MappingProcessStatus::
                  kMapInitializationDeferred ||
          process_result.status ==
              fast_lio::core::MappingProcessStatus::kMapInitialized) {
        continue;
      }
      if (!process_result.output_eligible ||
          !process_result.pre_update_state.has_value() ||
          !process_result.post_update_state.has_value() ||
          process_result.logical_stage_count >
              process_result.logical_stages.size()) {
        ROS_FATAL(
            "Mapping engine returned an invalid success result");
        runtime_fault_latched = true;
        break;
      }

      const double relative_time_seconds =
          current_lidar_begin_time - first_lidar_time;
      std::array<bool, 5> consumed_stages{};
      bool invalid_stage_sequence = false;
      for (std::size_t stage_index = 0;
           stage_index < process_result.logical_stage_count;
           ++stage_index) {
        const fast_lio::core::MappingLogicalStage stage =
            process_result.logical_stages[stage_index];
        const std::size_t stage_value =
            static_cast<std::size_t>(stage);
        if (stage_value >= consumed_stages.size() ||
            consumed_stages[stage_value]) {
          invalid_stage_sequence = true;
          break;
        }
        consumed_stages[stage_value] = true;

        switch (stage) {
          case fast_lio::core::MappingLogicalStage::kPreUpdateLog:
            writeStateLog(
                fout_pre,
                relative_time_seconds,
                *process_result.pre_update_state,
                legacy_pre_euler,
                0,
                false);
            break;
          case fast_lio::core::MappingLogicalStage::
              kMeasurementDiagnostics:
            publish_measurement_diagnostics(process_result);
            break;
          case fast_lio::core::MappingLogicalStage::kCurrentOdometry:
            publish_odometry(
                pubOdomAftMapped,
                lidar_end_time,
                process_result);
            break;
          case fast_lio::core::MappingLogicalStage::kMapCommit:
            break;
          case fast_lio::core::MappingLogicalStage::
              kPathCloudPcdStatistics: {
            if (!consumed_stages[static_cast<std::size_t>(
                    fast_lio::core::MappingLogicalStage::kMapCommit)]) {
              invalid_stage_sequence = true;
              break;
            }
            const StateSnapshot& state =
                *process_result.post_update_state;
            legacy_pre_euler =
                eulerDegrees(state.orientation_quaternion);
            if (path_en) {
              publish_path(pubPath, lidar_end_time, state);
            }
            if (scan_pub_en || pcd_save_en) {
              publish_frame_world(
                  pubLaserCloudFull,
                  *runtime_paths,
                  lidar_end_time,
                  process_result);
            }
            if (scan_pub_en && scan_body_pub_en) {
              publish_frame_body(
                  pubLaserCloudFull_body,
                  lidar_end_time,
                  process_result);
            }

            if (!runtime_pos_log) {
              break;
            }
            ++frame_num;
            const auto& timings = process_result.timings;
            const auto& statistics = process_result.statistics;
            average_total =
                average_total * (frame_num - 1) / frame_num +
                timings.total_seconds / frame_num;
            average_icp =
                average_icp * (frame_num - 1) / frame_num +
                timings.measurement_update_seconds / frame_num;
            average_match =
                average_match * (frame_num - 1) / frame_num +
                timings.matching_seconds / frame_num;
            average_solve =
                average_solve * (frame_num - 1) / frame_num +
                (timings.jacobian_construction_seconds +
                 timings.filter_solve_seconds) /
                    frame_num;
            average_model =
                average_model * (frame_num - 1) / frame_num +
                timings.jacobian_construction_seconds / frame_num;
            timing_records.push_back({
                current_lidar_begin_time,
                timings.total_seconds,
                statistics.undistorted_point_count,
                timings.map_incremental_seconds,
                0.0,
                statistics.deleted_point_count,
                timings.map_delete_seconds,
                statistics.map_total_point_count_before_update,
                statistics.map_total_point_count,
                average_total,
                statistics.inserted_point_count,
                current_preprocessing_duration_seconds});
            std::printf(
                "[ mapping ]: time: IMU + Map + Input Downsample: "
                "%0.6f ave match: %0.6f ave solve: %0.6f  "
                "ave ICP: %0.6f  map incre: %0.6f ave total: "
                "%0.6f icp: %0.6f construct H: %0.6f \n",
                timings.imu_and_downsample_seconds,
                average_match,
                average_solve,
                timings.measurement_update_seconds,
                timings.map_incremental_seconds,
                average_total,
                average_icp,
                average_model);
            writeStateLog(
                fout_out,
                relative_time_seconds,
                state,
                legacy_pre_euler,
                statistics.undistorted_point_count,
                true);
            dump_lio_state_to_log(
                fp, relative_time_seconds, state);
            break;
          }
        }
        if (invalid_stage_sequence) {
          break;
        }
      }
      if (invalid_stage_sequence ||
          !std::all_of(
              consumed_stages.begin(),
              consumed_stages.end(),
              [](bool consumed) { return consumed; })) {
        ROS_FATAL(
            "Mapping engine returned an invalid logical stage sequence");
        runtime_fault_latched = true;
        break;
      }
    }

    status = ros::ok();
    rate.sleep();
  }

  if (!pcl_wait_save->empty() && pcd_save_en) {
    const std::string file_name = "scans.pcd";
    const std::string all_points_dir =
        runtime_paths->pcdFile(file_name);
    pcl::PCDWriter pcd_writer;
    if (pcd_writer.writeBinary(
            all_points_dir, *pcl_wait_save) == 0) {
      std::cout
          << "current scan saved to "
          << all_points_dir
          << std::endl;
    } else {
      ROS_ERROR(
          "Failed to save PCD to %s",
          all_points_dir.c_str());
    }
  }

  fout_out.close();
  fout_pre.close();
  fout_dbg.close();
  if (fp != nullptr) {
    std::fclose(fp);
  }

  if (runtime_pos_log) {
    std::vector<double> t;
    std::vector<double> s_vec;
    std::vector<double> s_vec2;
    std::vector<double> s_vec3;
    std::vector<double> s_vec5;
    FILE *fp2;
    const std::string log_dir =
        runtime_paths->logFile("fast_lio_time_log.csv");
    fp2 = std::fopen(log_dir.c_str(), "w");
    if (fp2 == nullptr) {
      ROS_ERROR(
          "Cannot open runtime timing log '%s'",
          log_dir.c_str());
    } else {
      fprintf(fp2,"time_stamp, total time, scan point size, incremental time, search time, delete size, delete time, tree size st, tree size end, add point size, preprocess time\n");
      for (const TimingRecord& record : timing_records) {
        fprintf(
            fp2,
            "%0.8f,%0.8f,%d,%0.8f,%0.8f,%d,%0.8f,%d,%d,%d,%0.8f\n",
            record.timestamp_seconds,
            record.total_seconds,
            static_cast<int>(record.scan_point_count),
            record.incremental_seconds,
            record.search_seconds,
            static_cast<int>(record.deleted_point_count),
            record.deletion_seconds,
            static_cast<int>(record.tree_size_before),
            static_cast<int>(record.tree_size_after),
            static_cast<int>(record.inserted_point_count),
            record.preprocessing_seconds);
        t.push_back(record.timestamp_seconds);
        s_vec.push_back(record.average_total_seconds);
        s_vec2.push_back(
            record.incremental_seconds +
            record.deletion_seconds);
        s_vec3.push_back(record.search_seconds);
        s_vec5.push_back(record.total_seconds);
      }
      std::fclose(fp2);
    }
  }

  return runtime_fault_latched ? 1 : 0;
}
