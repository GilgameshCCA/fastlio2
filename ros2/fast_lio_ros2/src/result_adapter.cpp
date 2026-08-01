#include "result_adapter.hpp"

#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <string>
#include <utility>

#include <builtin_interfaces/msg/time.hpp>
#include <sensor_msgs/msg/point_field.hpp>

namespace fast_lio {
namespace ros2 {
namespace {

constexpr std::uint32_t kPointFieldBytes = sizeof(float);
constexpr std::uint32_t kPointStep = 4U * kPointFieldBytes;

// Converts finite nonnegative seconds using the ROS 1 rounding convention.
bool makeStamp(
    double seconds,
    builtin_interfaces::msg::Time& stamp) {
  if (!std::isfinite(seconds) || seconds < 0.0) {
    return false;
  }
  const double integral = std::floor(seconds);
  if (integral > std::numeric_limits<std::int32_t>::max()) {
    return false;
  }
  std::int64_t sec = static_cast<std::int64_t>(integral);
  std::int64_t nanosec = static_cast<std::int64_t>(
      std::llround((seconds - integral) * 1.0e9));
  if (nanosec == 1000000000LL) {
    ++sec;
    nanosec = 0;
  }
  if (sec > std::numeric_limits<std::int32_t>::max()) {
    return false;
  }
  stamp.sec = static_cast<std::int32_t>(sec);
  stamp.nanosec = static_cast<std::uint32_t>(nanosec);
  return true;
}

// Copies one raw x/y/z/w public quaternion into a ROS quaternion value.
template <typename Quaternion>
void copyOrientation(
    const core::StateSnapshot& state,
    Quaternion& output) {
  output.x = state.orientation_quaternion[0];
  output.y = state.orientation_quaternion[1];
  output.z = state.orientation_quaternion[2];
  output.w = state.orientation_quaternion[3];
}

// Returns one exact FLOAT32 PointCloud2 field description.
sensor_msgs::msg::PointField makePointField(
    const char* name,
    std::uint32_t offset) {
  sensor_msgs::msg::PointField field;
  field.name = name;
  field.offset = offset;
  field.datatype = sensor_msgs::msg::PointField::FLOAT32;
  field.count = 1U;
  return field;
}

// Returns whether native point bytes use big-endian order.
bool nativeIsBigEndian() {
  const std::uint16_t marker = 0x0102U;
  return *reinterpret_cast<const std::uint8_t*>(&marker) == 0x01U;
}

// Serializes one selected const view directly into one PointCloud2 payload.
FrameMessageConversionStatus serializePointCloud(
    const core::PointCloudView& view,
    const builtin_interfaces::msg::Time& stamp,
    const char* frame_id,
    sensor_msgs::msg::PointCloud2& output) {
  if ((view.size == 0U && view.data != nullptr) ||
      (view.size != 0U && view.data == nullptr)) {
    return FrameMessageConversionStatus::kInvalidPointView;
  }
  if (view.size > std::numeric_limits<std::uint32_t>::max()) {
    return FrameMessageConversionStatus::kPointCountOverflow;
  }
  const std::uint64_t metadata_size =
      static_cast<std::uint64_t>(view.metadata.width) *
      view.metadata.height;
  if (view.size != 0U &&
      (view.metadata.width == 0U || view.metadata.height == 0U ||
       metadata_size != view.size)) {
    return FrameMessageConversionStatus::kInvalidPointView;
  }
  const std::uint32_t width = view.size == 0U
      ? 0U
      : view.metadata.width;
  const std::uint32_t height = view.size == 0U
      ? 1U
      : view.metadata.height;
  if (width > std::numeric_limits<std::uint32_t>::max() / kPointStep ||
      view.size > std::numeric_limits<std::size_t>::max() / kPointStep) {
    return FrameMessageConversionStatus::kPointCountOverflow;
  }

  output.header.stamp = stamp;
  output.header.frame_id = frame_id;
  output.height = height;
  output.width = width;
  output.fields = {
      makePointField("x", 0U),
      makePointField("y", kPointFieldBytes),
      makePointField("z", 2U * kPointFieldBytes),
      makePointField("intensity", 3U * kPointFieldBytes)};
  output.is_bigendian = nativeIsBigEndian();
  output.point_step = kPointStep;
  output.row_step = width * kPointStep;
  output.is_dense = view.metadata.is_dense;
  output.data.resize(view.size * kPointStep);
  for (std::size_t index = 0; index < view.size; ++index) {
    const auto& point = view.data[index];
    std::uint8_t* target = output.data.data() + index * kPointStep;
    std::memcpy(target, &point.x, sizeof(point.x));
    std::memcpy(target + kPointFieldBytes, &point.y, sizeof(point.y));
    std::memcpy(target + 2U * kPointFieldBytes, &point.z, sizeof(point.z));
    std::memcpy(
        target + 3U * kPointFieldBytes,
        &point.intensity,
        sizeof(point.intensity));
  }
  return FrameMessageConversionStatus::kAccepted;
}

}  // namespace

// Converts one immutable public result into all selected ROS message values.
FrameMessageConversion convertFrameResultMessages(
    const core::FrameResult& result,
    ResultMessageSelection selection) {
  builtin_interfaces::msg::Time stamp;
  if (!makeStamp(result.lidar_end_time_seconds, stamp)) {
    return {FrameMessageConversionStatus::kInvalidTimestamp, std::nullopt};
  }

  FrameMessages messages;
  messages.odometry.header.stamp = stamp;
  messages.odometry.header.frame_id = "camera_init";
  messages.odometry.child_frame_id = "body";
  messages.odometry.pose.pose.position.x =
      result.post_update_state.position[0];
  messages.odometry.pose.pose.position.y =
      result.post_update_state.position[1];
  messages.odometry.pose.pose.position.z =
      result.post_update_state.position[2];
  copyOrientation(
      result.post_update_state,
      messages.odometry.pose.pose.orientation);
  messages.odometry.pose.covariance =
      result.current_odometry_covariance;

  messages.transform.header.stamp = stamp;
  messages.transform.header.frame_id = "camera_init";
  messages.transform.child_frame_id = "body";
  messages.transform.transform.translation.x =
      result.post_update_state.position[0];
  messages.transform.transform.translation.y =
      result.post_update_state.position[1];
  messages.transform.transform.translation.z =
      result.post_update_state.position[2];
  copyOrientation(
      result.post_update_state,
      messages.transform.transform.rotation);

  if (selection.scan_enabled) {
    sensor_msgs::msg::PointCloud2 cloud;
    const core::PointCloudView& view =
        selection.dense_enabled
        ? result.undistorted_world
        : result.downsampled_world;
    const auto status = serializePointCloud(
        view, stamp, "camera_init", cloud);
    if (status != FrameMessageConversionStatus::kAccepted) {
      return {status, std::nullopt};
    }
    messages.registered_cloud.emplace(std::move(cloud));
  }

  if (selection.scan_enabled && selection.body_scan_enabled) {
    sensor_msgs::msg::PointCloud2 cloud;
    const auto status = serializePointCloud(
        result.undistorted_imu_body, stamp, "body", cloud);
    if (status != FrameMessageConversionStatus::kAccepted) {
      return {status, std::nullopt};
    }
    messages.body_cloud.emplace(std::move(cloud));
  }

  return {
      FrameMessageConversionStatus::kAccepted,
      std::move(messages)};
}

}  // namespace ros2
}  // namespace fast_lio
