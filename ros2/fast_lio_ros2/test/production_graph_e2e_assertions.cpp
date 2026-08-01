#include "production_graph_e2e_support.hpp"

#include <gtest/gtest.h>

#include <cstddef>
#include <cstring>

namespace fast_lio {
namespace ros2 {
namespace test {
namespace {

// Converts one ROS stamp back to source-clock seconds for comparison.
double stampSeconds(const builtin_interfaces::msg::Time& stamp) {
  return static_cast<double>(stamp.sec) +
      static_cast<double>(stamp.nanosec) * 1.0e-9;
}

// Reads one native FLOAT32 value from a validated cloud payload.
float cloudFloat(
    const sensor_msgs::msg::PointCloud2& cloud,
    std::size_t point,
    std::size_t field) {
  float value = 0.0F;
  std::memcpy(
      &value,
      cloud.data.data() + point * cloud.point_step + field * sizeof(float),
      sizeof(value));
  return value;
}

// Compares one serialized cloud with one immutable public-core point view.
void expectCloudMatches(
    const sensor_msgs::msg::PointCloud2& actual,
    const core::PointCloudView& expected,
    const char* frame) {
  EXPECT_EQ(actual.header.frame_id, frame);
  EXPECT_EQ(actual.width, expected.metadata.width);
  EXPECT_EQ(actual.height, expected.metadata.height);
  EXPECT_EQ(actual.is_dense, expected.metadata.is_dense);
  ASSERT_EQ(actual.fields.size(), 4U);
  EXPECT_EQ(actual.fields[0].name, "x");
  EXPECT_EQ(actual.fields[1].name, "y");
  EXPECT_EQ(actual.fields[2].name, "z");
  EXPECT_EQ(actual.fields[3].name, "intensity");
  EXPECT_EQ(actual.point_step, 16U);
  ASSERT_EQ(actual.data.size(), expected.size * actual.point_step);
  for (std::size_t index = 0; index < expected.size; ++index) {
    EXPECT_NEAR(cloudFloat(actual, index, 0U), expected.data[index].x, 1e-6);
    EXPECT_NEAR(cloudFloat(actual, index, 1U), expected.data[index].y, 1e-6);
    EXPECT_NEAR(cloudFloat(actual, index, 2U), expected.data[index].z, 1e-6);
    EXPECT_NEAR(
        cloudFloat(actual, index, 3U), expected.data[index].intensity, 1e-6);
  }
}

}  // namespace

// Compares every frozen ROS output field with the public-core oracle.
void expectInstalledRunMatchesReference(
    const InstalledGraphEvidence& evidence) {
  ASSERT_TRUE(static_cast<bool>(evidence.reference));
  const auto& expected = *evidence.reference;
  const auto& state = expected.post_update_state;
  EXPECT_GE(evidence.odometry_count, 1U);
  EXPECT_GE(evidence.transform_count, 1U);
  EXPECT_GE(evidence.registered_cloud_count, 1U);
  EXPECT_GE(evidence.body_cloud_count, 1U);
  EXPECT_EQ(evidence.odometry.header.frame_id, "camera_init");
  EXPECT_EQ(evidence.odometry.child_frame_id, "body");
  EXPECT_NEAR(
      stampSeconds(evidence.odometry.header.stamp),
      expected.lidar_end_time_seconds, 1e-9);
  EXPECT_NEAR(evidence.odometry.pose.pose.position.x, state.position[0], 1e-9);
  EXPECT_NEAR(evidence.odometry.pose.pose.position.y, state.position[1], 1e-9);
  EXPECT_NEAR(evidence.odometry.pose.pose.position.z, state.position[2], 1e-9);
  EXPECT_NEAR(
      evidence.odometry.pose.pose.orientation.x,
      state.orientation_quaternion[0], 1e-9);
  EXPECT_NEAR(
      evidence.odometry.pose.pose.orientation.y,
      state.orientation_quaternion[1], 1e-9);
  EXPECT_NEAR(
      evidence.odometry.pose.pose.orientation.z,
      state.orientation_quaternion[2], 1e-9);
  EXPECT_NEAR(
      evidence.odometry.pose.pose.orientation.w,
      state.orientation_quaternion[3], 1e-9);
  for (std::size_t index = 0;
       index < expected.current_odometry_covariance.size(); ++index) {
    EXPECT_NEAR(
        evidence.odometry.pose.covariance[index],
        expected.current_odometry_covariance[index], 1e-9);
  }

  EXPECT_EQ(evidence.transform.header.frame_id, "camera_init");
  EXPECT_EQ(evidence.transform.child_frame_id, "body");
  EXPECT_NEAR(
      stampSeconds(evidence.transform.header.stamp),
      expected.lidar_end_time_seconds, 1e-9);
  EXPECT_NEAR(
      evidence.transform.transform.translation.x, state.position[0], 1e-9);
  EXPECT_NEAR(
      evidence.transform.transform.translation.y, state.position[1], 1e-9);
  EXPECT_NEAR(
      evidence.transform.transform.translation.z, state.position[2], 1e-9);
  EXPECT_NEAR(
      evidence.transform.transform.rotation.x,
      state.orientation_quaternion[0], 1e-9);
  EXPECT_NEAR(
      evidence.transform.transform.rotation.y,
      state.orientation_quaternion[1], 1e-9);
  EXPECT_NEAR(
      evidence.transform.transform.rotation.z,
      state.orientation_quaternion[2], 1e-9);
  EXPECT_NEAR(
      evidence.transform.transform.rotation.w,
      state.orientation_quaternion[3], 1e-9);

  EXPECT_NEAR(
      stampSeconds(evidence.registered_cloud.header.stamp),
      expected.lidar_end_time_seconds, 1e-9);
  EXPECT_NEAR(
      stampSeconds(evidence.body_cloud.header.stamp),
      expected.lidar_end_time_seconds, 1e-9);
  expectCloudMatches(
      evidence.registered_cloud, expected.undistorted_world, "camera_init");
  expectCloudMatches(
      evidence.body_cloud, expected.undistorted_imu_body, "body");
}

}  // namespace test
}  // namespace ros2
}  // namespace fast_lio
