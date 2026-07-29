#ifndef FAST_LIO_ROS1_MAPPING_RESULT_ADAPTER_HPP
#define FAST_LIO_ROS1_MAPPING_RESULT_ADAPTER_HPP

#include "core/mapping_engine.hpp"

#include <geometry_msgs/TransformStamped.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/PointCloud2.h>

#include <string>

namespace fast_lio {
namespace ros1 {

/**
 * ROS 1 message conversion for one synchronous MappingResult.
 *
 * The adapter copies small state/covariance values into Odometry and TF,
 * serializes an engine-owned PCL cloud directly into PointCloud2, and appends
 * that same immutable cloud to caller-owned PCD storage. Callers must invoke
 * cloud functions before the next MappingEngine::process() call. The module
 * does not publish, broadcast, write files, retain views, choose output
 * policy, or mutate MappingEngine state.
 *
 * Example:
 *   auto odometry = makeOdometryMessage(end_time, result);
 *   auto cloud = makePointCloudMessage(
 *       end_time, "camera_init", result.undistorted_world);
 */

// Converts current state/covariance into the established Odometry frames.
nav_msgs::Odometry makeOdometryMessage(
    double lidar_end_time_seconds,
    const core::MappingResult& result);

// Converts current state into the matching camera_init-to-body transform.
geometry_msgs::TransformStamped makeTransformMessage(
    double lidar_end_time_seconds,
    const core::MappingResult& result);

// Serializes one live core cloud directly into a ROS point-cloud message.
sensor_msgs::PointCloud2 makePointCloudMessage(
    double lidar_end_time_seconds,
    const std::string& frame_id,
    const core::MappingPointCloudView& view);

// Appends one live core cloud directly into caller-owned PCD accumulation.
void appendPointCloudView(
    const core::MappingPointCloudView& view,
    core::MeasurementGroup::PointCloud& target);

}  // namespace ros1
}  // namespace fast_lio

#endif  // FAST_LIO_ROS1_MAPPING_RESULT_ADAPTER_HPP
