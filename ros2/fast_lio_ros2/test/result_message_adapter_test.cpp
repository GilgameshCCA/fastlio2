#include "result_adapter.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <string>

namespace {

using fast_lio::core::FrameResult;
using fast_lio::core::PointCloudView;
using fast_lio::ros2::FrameMessageConversionStatus;
using fast_lio::ros2::ResultMessageSelection;
using fast_lio::ros2::convertFrameResultMessages;

/**
 * Pure ROS 2 result-message conversion contract tests.
 *
 * Fixtures own every point backing view and inspect returned values only. The
 * tests do not publish, retain a lease, construct a PCL cloud, or exercise
 * runtime Path/PCD state that belongs to later tasks.
 */

// Returns a complete public result with distinctive state and covariance.
FrameResult makeResult() {
  FrameResult result;
  result.session_id = 7U;
  result.lidar_end_time_seconds = 42.25;
  result.post_update_state.position = {1.25, -2.5, 3.75};
  result.post_update_state.orientation_quaternion = {0.1, 0.2, 0.3, 0.9};
  for (std::size_t index = 0;
       index < result.current_odometry_covariance.size();
       ++index) {
    result.current_odometry_covariance[index] =
        static_cast<double>(index) + 0.5;
  }
  return result;
}

// Assigns a valid immutable view over caller-owned point storage.
template <std::size_t Size>
void setView(
    PointCloudView& view,
    const std::array<PointCloudView::Point, Size>& points,
    bool is_dense = true) {
  view.data = points.data();
  view.size = points.size();
  view.metadata.width = static_cast<std::uint32_t>(points.size());
  view.metadata.height = 1U;
  view.metadata.is_dense = is_dense;
}

// Reads one native FLOAT32 field from a PointCloud2 payload.
float readFloat(
    const sensor_msgs::msg::PointCloud2& cloud,
    std::size_t point,
    std::size_t offset) {
  float value = 0.0F;
  std::memcpy(
      &value,
      cloud.data.data() + point * cloud.point_step + offset,
      sizeof(value));
  return value;
}

// Verifies post-update pose, raw quaternion, current covariance and frames.
TEST(ResultMessageAdapterTest, ConvertsOdometryAndTransformExactly) {
  const FrameResult result = makeResult();
  const auto converted =
      convertFrameResultMessages(result, ResultMessageSelection{});
  ASSERT_EQ(converted.status, FrameMessageConversionStatus::kAccepted);
  ASSERT_TRUE(converted.value.has_value());
  const auto& messages = *converted.value;

  EXPECT_EQ(messages.odometry.header.frame_id, "camera_init");
  EXPECT_EQ(messages.odometry.child_frame_id, "body");
  EXPECT_EQ(messages.odometry.header.stamp.sec, 42);
  EXPECT_EQ(messages.odometry.header.stamp.nanosec, 250000000U);
  EXPECT_DOUBLE_EQ(messages.odometry.pose.pose.position.x, 1.25);
  EXPECT_DOUBLE_EQ(messages.odometry.pose.pose.position.y, -2.5);
  EXPECT_DOUBLE_EQ(messages.odometry.pose.pose.position.z, 3.75);
  EXPECT_DOUBLE_EQ(messages.odometry.pose.pose.orientation.x, 0.1);
  EXPECT_DOUBLE_EQ(messages.odometry.pose.pose.orientation.y, 0.2);
  EXPECT_DOUBLE_EQ(messages.odometry.pose.pose.orientation.z, 0.3);
  EXPECT_DOUBLE_EQ(messages.odometry.pose.pose.orientation.w, 0.9);
  for (std::size_t index = 0;
       index < messages.odometry.pose.covariance.size();
       ++index) {
    EXPECT_DOUBLE_EQ(
        messages.odometry.pose.covariance[index],
        static_cast<double>(index) + 0.5);
  }
  EXPECT_DOUBLE_EQ(messages.odometry.twist.twist.linear.x, 0.0);
  EXPECT_DOUBLE_EQ(messages.odometry.twist.twist.linear.y, 0.0);
  EXPECT_DOUBLE_EQ(messages.odometry.twist.twist.linear.z, 0.0);
  EXPECT_DOUBLE_EQ(messages.odometry.twist.twist.angular.x, 0.0);
  EXPECT_DOUBLE_EQ(messages.odometry.twist.twist.angular.y, 0.0);
  EXPECT_DOUBLE_EQ(messages.odometry.twist.twist.angular.z, 0.0);

  EXPECT_EQ(messages.transform.header.frame_id, "camera_init");
  EXPECT_EQ(messages.transform.child_frame_id, "body");
  EXPECT_EQ(messages.transform.header.stamp,
            messages.odometry.header.stamp);
  EXPECT_DOUBLE_EQ(messages.transform.transform.translation.x, 1.25);
  EXPECT_DOUBLE_EQ(messages.transform.transform.translation.y, -2.5);
  EXPECT_DOUBLE_EQ(messages.transform.transform.translation.z, 3.75);
  EXPECT_DOUBLE_EQ(messages.transform.transform.rotation.x, 0.1);
  EXPECT_DOUBLE_EQ(messages.transform.transform.rotation.y, 0.2);
  EXPECT_DOUBLE_EQ(messages.transform.transform.rotation.z, 0.3);
  EXPECT_DOUBLE_EQ(messages.transform.transform.rotation.w, 0.9);
  EXPECT_FALSE(messages.registered_cloud.has_value());
  EXPECT_FALSE(messages.body_cloud.has_value());
}

// Verifies dense selection, body source, exact fields and source immutability.
TEST(ResultMessageAdapterTest, SerializesSelectedConstViewsOnceInPointOrder) {
  FrameResult result = makeResult();
  std::array<PointCloudView::Point, 2> dense_world{};
  dense_world[0].x = 1.0F;
  dense_world[0].y = 2.0F;
  dense_world[0].z = 3.0F;
  dense_world[0].intensity = 4.0F;
  dense_world[1].x = -1.0F;
  dense_world[1].y = -2.0F;
  dense_world[1].z = -3.0F;
  dense_world[1].intensity = 8.0F;
  std::array<PointCloudView::Point, 1> sparse_world{};
  sparse_world[0].x = 10.0F;
  sparse_world[0].intensity = 11.0F;
  std::array<PointCloudView::Point, 1> body{};
  body[0].z = 12.0F;
  body[0].intensity = 13.0F;
  setView(result.undistorted_world, dense_world, false);
  setView(result.downsampled_world, sparse_world);
  setView(result.undistorted_imu_body, body);

  ResultMessageSelection selection;
  selection.scan_enabled = true;
  selection.dense_enabled = true;
  selection.body_scan_enabled = true;
  const auto converted = convertFrameResultMessages(result, selection);
  ASSERT_EQ(converted.status, FrameMessageConversionStatus::kAccepted);
  ASSERT_TRUE(converted.value.has_value());
  ASSERT_TRUE(converted.value->registered_cloud.has_value());
  ASSERT_TRUE(converted.value->body_cloud.has_value());
  const auto& world = *converted.value->registered_cloud;
  const auto& body_message = *converted.value->body_cloud;

  ASSERT_EQ(world.fields.size(), 4U);
  const std::array<std::string, 4> names = {"x", "y", "z", "intensity"};
  for (std::size_t index = 0; index < names.size(); ++index) {
    EXPECT_EQ(world.fields[index].name, names[index]);
    EXPECT_EQ(world.fields[index].offset, index * sizeof(float));
    EXPECT_EQ(world.fields[index].datatype,
              sensor_msgs::msg::PointField::FLOAT32);
    EXPECT_EQ(world.fields[index].count, 1U);
  }
  EXPECT_EQ(world.header.frame_id, "camera_init");
  EXPECT_EQ(world.header.stamp.sec, 42);
  EXPECT_EQ(world.header.stamp.nanosec, 250000000U);
  EXPECT_EQ(world.width, 2U);
  EXPECT_EQ(world.height, 1U);
  EXPECT_EQ(world.point_step, 4U * sizeof(float));
  EXPECT_EQ(world.row_step, 2U * 4U * sizeof(float));
  EXPECT_EQ(world.data.size(), 2U * 4U * sizeof(float));
  EXPECT_FALSE(world.is_dense);
  EXPECT_FLOAT_EQ(readFloat(world, 0U, 0U), 1.0F);
  EXPECT_FLOAT_EQ(readFloat(world, 0U, 4U), 2.0F);
  EXPECT_FLOAT_EQ(readFloat(world, 0U, 8U), 3.0F);
  EXPECT_FLOAT_EQ(readFloat(world, 0U, 12U), 4.0F);
  EXPECT_FLOAT_EQ(readFloat(world, 1U, 0U), -1.0F);
  EXPECT_FLOAT_EQ(readFloat(world, 1U, 12U), 8.0F);
  EXPECT_EQ(body_message.header.frame_id, "body");
  EXPECT_FLOAT_EQ(readFloat(body_message, 0U, 8U), 12.0F);
  EXPECT_FLOAT_EQ(readFloat(body_message, 0U, 12U), 13.0F);
  EXPECT_FLOAT_EQ(dense_world[0].x, 1.0F);
  EXPECT_FLOAT_EQ(body[0].intensity, 13.0F);

  selection.dense_enabled = false;
  const auto sparse = convertFrameResultMessages(result, selection);
  ASSERT_TRUE(sparse.value.has_value());
  ASSERT_TRUE(sparse.value->registered_cloud.has_value());
  EXPECT_EQ(sparse.value->registered_cloud->width, 1U);
  EXPECT_FLOAT_EQ(
      readFloat(*sparse.value->registered_cloud, 0U, 0U), 10.0F);
  EXPECT_FLOAT_EQ(
      readFloat(*sparse.value->registered_cloud, 0U, 12U), 11.0F);
}

// Verifies disabled cloud products neither materialize nor inspect their views.
TEST(ResultMessageAdapterTest, DisabledProductsRemainAbsent) {
  FrameResult result = makeResult();
  result.undistorted_world.size = 1U;
  result.undistorted_world.data = nullptr;
  result.undistorted_imu_body.size = 1U;
  result.undistorted_imu_body.data = nullptr;

  ResultMessageSelection selection;
  selection.body_scan_enabled = true;
  const auto converted = convertFrameResultMessages(result, selection);
  ASSERT_EQ(converted.status, FrameMessageConversionStatus::kAccepted);
  ASSERT_TRUE(converted.value.has_value());
  EXPECT_FALSE(converted.value->registered_cloud.has_value());
  EXPECT_FALSE(converted.value->body_cloud.has_value());
}

// Verifies invalid time and selected invalid views return closed failures.
TEST(ResultMessageAdapterTest, RejectsInvalidTimestampAndSelectedView) {
  FrameResult invalid_time = makeResult();
  invalid_time.lidar_end_time_seconds =
      std::numeric_limits<double>::quiet_NaN();
  const auto time_result =
      convertFrameResultMessages(invalid_time, ResultMessageSelection{});
  EXPECT_EQ(
      time_result.status,
      FrameMessageConversionStatus::kInvalidTimestamp);
  EXPECT_FALSE(time_result.value.has_value());

  FrameResult invalid_view = makeResult();
  invalid_view.undistorted_world.size = 1U;
  invalid_view.undistorted_world.data = nullptr;
  invalid_view.undistorted_world.metadata.width = 1U;
  invalid_view.undistorted_world.metadata.height = 1U;
  ResultMessageSelection selection;
  selection.scan_enabled = true;
  selection.dense_enabled = true;
  const auto view_result =
      convertFrameResultMessages(invalid_view, selection);
  EXPECT_EQ(
      view_result.status,
      FrameMessageConversionStatus::kInvalidPointView);
  EXPECT_FALSE(view_result.value.has_value());
}

}  // namespace
