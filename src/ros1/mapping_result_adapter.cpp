#include "ros1/mapping_result_adapter.hpp"

#include <pcl_conversions/pcl_conversions.h>
#include <ros/time.h>

#include <stdexcept>

namespace fast_lio {
namespace ros1 {
namespace {

// Returns the required post-update state or rejects an incomplete result.
const core::MappingStateSnapshot& requirePostUpdateState(
    const core::MappingResult& result) {
  if (!result.output_eligible ||
      !result.post_update_state.has_value()) {
    throw std::invalid_argument(
        "mapping result has no eligible post-update state");
  }
  return *result.post_update_state;
}

// Copies the fixed x/y/z/w orientation into one ROS quaternion.
void copyOrientation(
    const core::MappingStateSnapshot& state,
    geometry_msgs::Quaternion& output) {
  output.x = state.orientation_quaternion[0];
  output.y = state.orientation_quaternion[1];
  output.z = state.orientation_quaternion[2];
  output.w = state.orientation_quaternion[3];
}

// Returns the required live PCL source or rejects an absent materialization.
const core::MeasurementGroup::PointCloud& requireCloud(
    const core::MappingPointCloudView& view) {
  if (view.cloud == nullptr ||
      view.cloud->size() != view.size ||
      (view.empty() ? view.data != nullptr
                    : view.cloud->points.data() != view.data)) {
    throw std::invalid_argument(
        "mapping point-cloud view is not live");
  }
  return *view.cloud;
}

}  // namespace

// Maps current state and D3-11 current covariance into Odometry.
nav_msgs::Odometry makeOdometryMessage(
    double lidar_end_time_seconds,
    const core::MappingResult& result) {
  const core::MappingStateSnapshot& state =
      requirePostUpdateState(result);
  nav_msgs::Odometry output;
  output.header.frame_id = "camera_init";
  output.child_frame_id = "body";
  output.header.stamp =
      ros::Time().fromSec(lidar_end_time_seconds);
  output.pose.pose.position.x = state.position[0];
  output.pose.pose.position.y = state.position[1];
  output.pose.pose.position.z = state.position[2];
  copyOrientation(state, output.pose.pose.orientation);
  for (std::size_t index = 0;
       index < result.current_odometry_covariance.size();
       ++index) {
    output.pose.covariance[index] =
        result.current_odometry_covariance[index];
  }
  return output;
}

// Maps the same current pose into the established TF frame pair.
geometry_msgs::TransformStamped makeTransformMessage(
    double lidar_end_time_seconds,
    const core::MappingResult& result) {
  const core::MappingStateSnapshot& state =
      requirePostUpdateState(result);
  geometry_msgs::TransformStamped output;
  output.header.frame_id = "camera_init";
  output.child_frame_id = "body";
  output.header.stamp =
      ros::Time().fromSec(lidar_end_time_seconds);
  output.transform.translation.x = state.position[0];
  output.transform.translation.y = state.position[1];
  output.transform.translation.z = state.position[2];
  copyOrientation(state, output.transform.rotation);
  return output;
}

// Lets PCL serialize the engine-owned cloud without an intermediate cloud.
sensor_msgs::PointCloud2 makePointCloudMessage(
    double lidar_end_time_seconds,
    const std::string& frame_id,
    const core::MappingPointCloudView& view) {
  sensor_msgs::PointCloud2 output;
  pcl::toROSMsg(requireCloud(view), output);
  output.header.stamp =
      ros::Time().fromSec(lidar_end_time_seconds);
  output.header.frame_id = frame_id;
  return output;
}

// Appends directly from engine-owned storage into the existing PCD buffer.
void appendPointCloudView(
    const core::MappingPointCloudView& view,
    core::MeasurementGroup::PointCloud& target) {
  target += requireCloud(view);
}

}  // namespace ros1
}  // namespace fast_lio
