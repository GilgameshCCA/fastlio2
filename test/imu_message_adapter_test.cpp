#include "ros1/imu_message_adapter.hpp"

#include <sensor_msgs/Imu.h>

#include <array>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>

namespace {

using fast_lio::core::ImuSample;

template <typename T, typename = void>
struct HasAmbiguousAcceleration : std::false_type {};

template <typename T>
struct HasAmbiguousAcceleration<
    T,
    std::void_t<decltype(std::declval<T>().linear_acceleration)>>
    : std::true_type {};

template <typename T, typename = void>
struct HasAmbiguousAngularVelocity : std::false_type {};

template <typename T>
struct HasAmbiguousAngularVelocity<
    T,
    std::void_t<decltype(std::declval<T>().angular_velocity)>>
    : std::true_type {};

// Stops the adapter contract test with one precise diagnostic.
void require(bool condition, const std::string& message) {
  if (!condition) {
    throw std::runtime_error(message);
  }
}

// Verifies that ROS IMU fields and the core value type share scalar precision.
void verifyImuTypeBoundary() {
  using RosAccelerationScalar = std::remove_cv_t<std::remove_reference_t<
      decltype(std::declval<sensor_msgs::Imu>().linear_acceleration.x)>>;
  using RosAngularVelocityScalar = std::remove_cv_t<std::remove_reference_t<
      decltype(std::declval<sensor_msgs::Imu>().angular_velocity.x)>>;
  using CoreAccelerationScalar =
      typename decltype(ImuSample::specific_force_g)::value_type;
  using CoreAngularVelocityScalar =
      typename decltype(
          ImuSample::angular_velocity_rad_per_second)::value_type;

  static_assert(std::is_same_v<RosAccelerationScalar, double>);
  static_assert(std::is_same_v<RosAngularVelocityScalar, double>);
  static_assert(std::is_same_v<CoreAccelerationScalar, double>);
  static_assert(std::is_same_v<CoreAngularVelocityScalar, double>);
  static_assert(
      std::tuple_size_v<decltype(ImuSample::specific_force_g)> == 3);
  static_assert(
      std::tuple_size_v<
          decltype(ImuSample::angular_velocity_rad_per_second)> == 3);
  static_assert(!HasAmbiguousAcceleration<ImuSample>::value);
  static_assert(!HasAmbiguousAngularVelocity<ImuSample>::value);
  static_assert(std::is_standard_layout_v<ImuSample>);
}

// Builds one message whose unrelated fields make accidental copying visible.
sensor_msgs::Imu makeMessage() {
  sensor_msgs::Imu message;
  message.header.stamp.fromSec(12.25);
  message.linear_acceleration.x = 1.0;
  message.linear_acceleration.y = -2.0;
  message.linear_acceleration.z = 3.5;
  message.angular_velocity.x = -4.0;
  message.angular_velocity.y = 5.25;
  message.angular_velocity.z = -6.5;
  message.orientation.x = std::numeric_limits<double>::quiet_NaN();
  message.orientation_covariance[0] =
      std::numeric_limits<double>::infinity();
  return message;
}

// Compares every field in the small core-owned IMU value.
bool samplesEqual(const ImuSample& left, const ImuSample& right) {
  return left.raw_timestamp_seconds == right.raw_timestamp_seconds &&
      left.specific_force_g == right.specific_force_g &&
      left.angular_velocity_rad_per_second ==
          right.angular_velocity_rad_per_second;
}

// Verifies successful conversion copies only time, acceleration, and velocity.
void verifySuccessfulConversion() {
  const sensor_msgs::Imu message = makeMessage();
  ImuSample sample{-1.0, {-1.0, -1.0, -1.0}, {-1.0, -1.0, -1.0}};

  require(
      fast_lio::ros1::convertImuMessage(message, sample),
      "finite IMU message was rejected");
  require(sample.raw_timestamp_seconds == 12.25, "IMU timestamp changed");
  require(
      sample.specific_force_g == std::array<double, 3>{1.0, -2.0, 3.5},
      "IMU specific-force values were converted");
  require(
      sample.angular_velocity_rad_per_second ==
          std::array<double, 3>{-4.0, 5.25, -6.5},
      "IMU angular-velocity fields changed");
}

// Verifies every non-finite copied sensor field is rejected atomically.
void verifyNonFiniteRejection() {
  const ImuSample sentinel{8.0, {7.0, 6.0, 5.0}, {4.0, 3.0, 2.0}};
  for (int field = 0; field < 6; ++field) {
    const double non_finite_values[] = {
        std::numeric_limits<double>::quiet_NaN(),
        std::numeric_limits<double>::infinity(),
        -std::numeric_limits<double>::infinity()};
    for (double non_finite : non_finite_values) {
      sensor_msgs::Imu message = makeMessage();
      double* values[] = {
          &message.linear_acceleration.x,
          &message.linear_acceleration.y,
          &message.linear_acceleration.z,
          &message.angular_velocity.x,
          &message.angular_velocity.y,
          &message.angular_velocity.z};
      *values[field] = non_finite;

      ImuSample sample = sentinel;
      require(
          !fast_lio::ros1::convertImuMessage(message, sample),
          "non-finite IMU field was accepted");
      require(
          samplesEqual(sample, sentinel),
          "failed IMU conversion modified the target");
    }
  }
}

}  // namespace

// Runs the production ROS/core IMU adapter contract.
int main() {
  try {
    verifyImuTypeBoundary();
    verifySuccessfulConversion();
    verifyNonFiniteRejection();
    std::cout << "IMU message adapter contract passed\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "IMU message adapter contract failed: "
              << error.what() << '\n';
    return 1;
  }
}
