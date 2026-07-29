#include "ros1/mapping_result_adapter.hpp"

#include <pcl_conversions/pcl_conversions.h>

#include <cmath>
#include <stdexcept>
#include <string>

namespace {

// Stops the adapter contract with one precise diagnostic.
void require(bool condition, const std::string& message) {
  if (!condition) {
    throw std::runtime_error(message);
  }
}

// Reports whether two ROS times have the same represented seconds.
bool timeEquals(const ros::Time& time, double expected_seconds) {
  return std::fabs(time.toSec() - expected_seconds) <= 1e-9;
}

}  // namespace

// Verifies Odometry, TF, direct cloud serialization, and PCD accumulation.
void verifyMappingResultAdapterContract() {
  fast_lio::core::MappingResult result;
  result.status =
      fast_lio::core::MappingProcessStatus::kUpdated;
  result.fault = fast_lio::core::MappingFaultReason::kNone;
  result.output_eligible = true;
  fast_lio::core::MappingStateSnapshot state;
  state.position = {1.25, -2.5, 3.75};
  state.orientation_quaternion = {0.1, 0.2, 0.3, 0.9};
  result.post_update_state = state;
  for (std::size_t index = 0;
       index < result.current_odometry_covariance.size();
       ++index) {
    result.current_odometry_covariance[index] =
        static_cast<double>(index) + 0.5;
  }

  const nav_msgs::Odometry odometry =
      fast_lio::ros1::makeOdometryMessage(42.25, result);
  require(
      odometry.header.frame_id == "camera_init" &&
          odometry.child_frame_id == "body" &&
          timeEquals(odometry.header.stamp, 42.25) &&
          odometry.pose.pose.position.x == 1.25 &&
          odometry.pose.pose.position.y == -2.5 &&
          odometry.pose.pose.position.z == 3.75 &&
          odometry.pose.pose.orientation.x == 0.1 &&
          odometry.pose.pose.orientation.y == 0.2 &&
          odometry.pose.pose.orientation.z == 0.3 &&
          odometry.pose.pose.orientation.w == 0.9,
      "mapping Odometry conversion changed");
  for (std::size_t index = 0;
       index < odometry.pose.covariance.size();
       ++index) {
    require(
        odometry.pose.covariance[index] ==
            static_cast<double>(index) + 0.5,
        "mapping Odometry covariance changed");
  }

  const geometry_msgs::TransformStamped transform =
      fast_lio::ros1::makeTransformMessage(42.25, result);
  require(
      transform.header.frame_id == "camera_init" &&
          transform.child_frame_id == "body" &&
          timeEquals(transform.header.stamp, 42.25) &&
          transform.transform.translation.x == 1.25 &&
          transform.transform.translation.y == -2.5 &&
          transform.transform.translation.z == 3.75 &&
          transform.transform.rotation.x == 0.1 &&
          transform.transform.rotation.y == 0.2 &&
          transform.transform.rotation.z == 0.3 &&
          transform.transform.rotation.w == 0.9,
      "mapping TF conversion changed");

  fast_lio::core::MeasurementGroup::PointCloud source;
  source.resize(2);
  source.points[0].x = 1.0F;
  source.points[0].intensity = 2.0F;
  source.points[1].y = 3.0F;
  source.points[1].curvature = 4.0F;
  source.width = 2;
  source.height = 1;
  source.is_dense = true;
  fast_lio::core::MappingPointCloudView view;
  view.cloud = &source;
  view.data = source.points.data();
  view.size = source.size();

  const sensor_msgs::PointCloud2 message =
      fast_lio::ros1::makePointCloudMessage(
          43.5, "camera_init", view);
  require(
      timeEquals(message.header.stamp, 43.5) &&
          message.header.frame_id == "camera_init" &&
          message.width == 2 &&
          message.height == 1 &&
          !message.data.empty(),
      "mapping PointCloud2 conversion changed");
  fast_lio::core::MeasurementGroup::PointCloud restored;
  pcl::fromROSMsg(message, restored);
  require(
      restored.size() == 2 &&
          restored.points[0].x == 1.0F &&
          restored.points[0].intensity == 2.0F &&
          restored.points[1].y == 3.0F &&
          restored.points[1].curvature == 4.0F,
      "mapping PointCloud2 fields changed");

  fast_lio::core::MeasurementGroup::PointCloud accumulated;
  fast_lio::ros1::appendPointCloudView(view, accumulated);
  require(
      accumulated.size() == 2 &&
          accumulated.points[0].x == 1.0F &&
          accumulated.points[0].intensity == 2.0F &&
          accumulated.points[1].y == 3.0F &&
          accumulated.points[1].curvature == 4.0F,
      "mapping PCD accumulation changed");

  bool missing_cloud_rejected = false;
  try {
    (void)fast_lio::ros1::makePointCloudMessage(
        43.5,
        "camera_init",
        fast_lio::core::MappingPointCloudView{});
  } catch (const std::invalid_argument&) {
    missing_cloud_rejected = true;
  }
  require(
      missing_cloud_rejected,
      "missing mapping cloud was accepted");
}
