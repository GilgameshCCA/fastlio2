#include "imu_message_adapter.hpp"
#include "mid360_message_adapter.hpp"

#include <gtest/gtest.h>

#include <array>
#include <atomic>
#include <cstdint>
#include <limits>
#include <thread>
#include <type_traits>
#include <vector>

#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <sensor_msgs/msg/imu.hpp>

namespace {

using fast_lio::core::ImuSample;
using fast_lio::core::Mid360Frame;
using fast_lio::core::Mid360Point;
using fast_lio::ros2::ImuConversionStatus;
using fast_lio::ros2::Mid360ConversionStatus;
using fast_lio::ros2::convertImuMessage;
using fast_lio::ros2::convertMid360Message;

static_assert(
    std::is_nothrow_move_assignable<Mid360Frame>::value,
    "candidate-frame commit must preserve the strong exception guarantee");

/** Releases a fixed number of worker threads at one deterministic barrier. */
class StartGate {
 public:
  // Stores the exact number of workers that must arrive.
  explicit StartGate(std::size_t participants)
      : participants_(participants) {}

  // Blocks each worker until the final participant arrives.
  void arriveAndWait() {
    if (arrived_.fetch_add(1, std::memory_order_acq_rel) + 1 ==
        participants_) {
      released_.store(true, std::memory_order_release);
    }
    while (!released_.load(std::memory_order_acquire)) {
      std::this_thread::yield();
    }
  }

 private:
  const std::size_t participants_;
  std::atomic<std::size_t> arrived_{0};
  std::atomic<bool> released_{false};
};

// Creates one nonempty target whose values expose any partial modification.
Mid360Frame sentinelFrame() {
  return {
      -12.5,
      {{9.0F, 8.0F, 7.0F, 6U, 5U, 4U, 3U}}};
}

// Creates one target whose values expose any partial IMU modification.
ImuSample sentinelImu() {
  return {-4.5, {9.0, 8.0, 7.0}, {6.0, 5.0, 4.0}};
}

// Compares every semantic field of two core points.
bool pointsEqual(const Mid360Point& lhs, const Mid360Point& rhs) {
  return lhs.x == rhs.x && lhs.y == rhs.y && lhs.z == rhs.z &&
      lhs.reflectivity == rhs.reflectivity && lhs.tag == rhs.tag &&
      lhs.line == rhs.line && lhs.offset_time == rhs.offset_time;
}

// Compares every semantic field of two core frames.
bool framesEqual(const Mid360Frame& lhs, const Mid360Frame& rhs) {
  if (lhs.timestamp_seconds != rhs.timestamp_seconds ||
      lhs.points.size() != rhs.points.size()) {
    return false;
  }
  for (std::size_t index = 0; index < lhs.points.size(); ++index) {
    if (!pointsEqual(lhs.points[index], rhs.points[index])) {
      return false;
    }
  }
  return true;
}

// Compares every copied field of two core IMU samples.
bool imuEqual(const ImuSample& lhs, const ImuSample& rhs) {
  return lhs.raw_timestamp_seconds == rhs.raw_timestamp_seconds &&
      lhs.specific_force_g == rhs.specific_force_g &&
      lhs.angular_velocity_rad_per_second ==
          rhs.angular_velocity_rad_per_second;
}

// Builds a two-point Driver2 message with distinct wire values.
livox_ros_driver2::msg::CustomMsg lidarMessage() {
  livox_ros_driver2::msg::CustomMsg message;
  message.header.stamp.sec = 123;
  message.header.stamp.nanosec = 456789012U;
  message.point_num = 2U;
  message.points.resize(2);
  message.points[0].x = 1.25F;
  message.points[0].y = -2.5F;
  message.points[0].z = 3.75F;
  message.points[0].reflectivity = 11U;
  message.points[0].tag = 22U;
  message.points[0].line = 3U;
  message.points[0].offset_time = 44U;
  message.points[1].x = -5.0F;
  message.points[1].y = 6.0F;
  message.points[1].z = -7.0F;
  message.points[1].reflectivity = 255U;
  message.points[1].tag = 48U;
  message.points[1].line = 0U;
  message.points[1].offset_time =
      std::numeric_limits<std::uint32_t>::max();
  return message;
}

// Builds one IMU message with distinct copied and deliberately ignored fields.
sensor_msgs::msg::Imu imuMessage() {
  sensor_msgs::msg::Imu message;
  message.header.stamp.sec = 321;
  message.header.stamp.nanosec = 125000000U;
  message.linear_acceleration.x = 0.125;
  message.linear_acceleration.y = -0.25;
  message.linear_acceleration.z = 1.5;
  message.angular_velocity.x = -2.0;
  message.angular_velocity.y = 3.0;
  message.angular_velocity.z = -4.0;
  message.orientation.w = std::numeric_limits<double>::quiet_NaN();
  message.orientation_covariance.fill(
      std::numeric_limits<double>::infinity());
  message.angular_velocity_covariance.fill(
      std::numeric_limits<double>::quiet_NaN());
  message.linear_acceleration_covariance.fill(
      -std::numeric_limits<double>::infinity());
  return message;
}

// Verifies exact Driver2 field, unit, source order, and timestamp preservation.
TEST(InputAdapterTest, ConvertsMid360FieldsWithoutTransformation) {
  const auto message = lidarMessage();
  Mid360Frame frame = sentinelFrame();

  EXPECT_EQ(
      convertMid360Message(message, frame),
      Mid360ConversionStatus::kAccepted);
  EXPECT_DOUBLE_EQ(frame.timestamp_seconds, 123.456789012);
  ASSERT_EQ(frame.points.size(), 2U);
  EXPECT_TRUE(pointsEqual(
      frame.points[0],
      {1.25F, -2.5F, 3.75F, 11U, 22U, 3U, 44U}));
  EXPECT_TRUE(pointsEqual(
      frame.points[1],
      {-5.0F, 6.0F, -7.0F, 255U, 48U, 0U,
       std::numeric_limits<std::uint32_t>::max()}));
}

// Verifies empty and representational time/coordinate boundaries are accepted.
TEST(InputAdapterTest, AcceptsMid360RepresentationalBoundaries) {
  auto message = lidarMessage();
  message.header.stamp.sec = std::numeric_limits<std::int32_t>::min();
  message.header.stamp.nanosec = 999999999U;
  message.point_num = 0U;
  message.points.clear();
  Mid360Frame frame = sentinelFrame();

  EXPECT_EQ(
      convertMid360Message(message, frame),
      Mid360ConversionStatus::kAccepted);
  EXPECT_DOUBLE_EQ(
      frame.timestamp_seconds,
      static_cast<double>(std::numeric_limits<std::int32_t>::min()) +
          0.999999999);
  EXPECT_TRUE(frame.points.empty());
}

// Verifies count mismatch is closed before touching the caller target.
TEST(InputAdapterTest, RejectsMid360PointCountMismatchWithoutPartialOutput) {
  auto message = lidarMessage();
  message.point_num = 3U;
  Mid360Frame frame = sentinelFrame();
  const Mid360Frame before = sentinelFrame();

  EXPECT_EQ(
      convertMid360Message(message, frame),
      Mid360ConversionStatus::kPointCountMismatch);
  EXPECT_TRUE(framesEqual(frame, before));
}

// Verifies each non-finite Cartesian component leaves the target unchanged.
TEST(InputAdapterTest, RejectsNonFiniteMid360CoordinatesWithoutPartialOutput) {
  const std::vector<float> invalid_values{
      std::numeric_limits<float>::quiet_NaN(),
      std::numeric_limits<float>::infinity(),
      -std::numeric_limits<float>::infinity()};
  for (std::size_t axis = 0; axis < 3; ++axis) {
    for (float value : invalid_values) {
      auto message = lidarMessage();
      float* coordinates[] = {
          &message.points[1].x,
          &message.points[1].y,
          &message.points[1].z};
      *coordinates[axis] = value;
      Mid360Frame frame = sentinelFrame();
      const Mid360Frame before = sentinelFrame();

      EXPECT_EQ(
          convertMid360Message(message, frame),
          Mid360ConversionStatus::kNonFinitePointCoordinate);
      EXPECT_TRUE(framesEqual(frame, before));
    }
  }
}

// Verifies only timestamp, native specific force, and angular rate are copied.
TEST(InputAdapterTest, ConvertsImuFieldsAndIgnoresOrientationAndCovariance) {
  const auto message = imuMessage();
  ImuSample sample = sentinelImu();

  EXPECT_EQ(convertImuMessage(message, sample), ImuConversionStatus::kAccepted);
  EXPECT_DOUBLE_EQ(sample.raw_timestamp_seconds, 321.125);
  EXPECT_EQ(sample.specific_force_g, (std::array<double, 3>{0.125, -0.25, 1.5}));
  EXPECT_EQ(
      sample.angular_velocity_rad_per_second,
      (std::array<double, 3>{-2.0, 3.0, -4.0}));
}

// Verifies ROS integer timestamps remain finite at their representable edges.
TEST(InputAdapterTest, AcceptsImuTimestampRepresentationBoundaries) {
  auto message = imuMessage();
  message.header.stamp.sec = std::numeric_limits<std::int32_t>::max();
  message.header.stamp.nanosec = 999999999U;
  ImuSample sample = sentinelImu();

  EXPECT_EQ(convertImuMessage(message, sample), ImuConversionStatus::kAccepted);
  EXPECT_DOUBLE_EQ(
      sample.raw_timestamp_seconds,
      static_cast<double>(std::numeric_limits<std::int32_t>::max()) +
          0.999999999);
}

// Verifies every non-finite specific-force axis leaves the target unchanged.
TEST(InputAdapterTest, RejectsNonFiniteSpecificForceWithoutPartialOutput) {
  const std::vector<double> invalid_values{
      std::numeric_limits<double>::quiet_NaN(),
      std::numeric_limits<double>::infinity(),
      -std::numeric_limits<double>::infinity()};
  for (std::size_t axis = 0; axis < 3; ++axis) {
    for (double value : invalid_values) {
      auto message = imuMessage();
      double* components[] = {
          &message.linear_acceleration.x,
          &message.linear_acceleration.y,
          &message.linear_acceleration.z};
      *components[axis] = value;
      ImuSample sample = sentinelImu();
      const ImuSample before = sample;

      EXPECT_EQ(
          convertImuMessage(message, sample),
          ImuConversionStatus::kNonFiniteSpecificForce);
      EXPECT_TRUE(imuEqual(sample, before));
    }
  }
}

// Verifies every non-finite angular-rate axis leaves the target unchanged.
TEST(InputAdapterTest, RejectsNonFiniteAngularVelocityWithoutPartialOutput) {
  const std::vector<double> invalid_values{
      std::numeric_limits<double>::quiet_NaN(),
      std::numeric_limits<double>::infinity(),
      -std::numeric_limits<double>::infinity()};
  for (std::size_t axis = 0; axis < 3; ++axis) {
    for (double value : invalid_values) {
      auto message = imuMessage();
      double* components[] = {
          &message.angular_velocity.x,
          &message.angular_velocity.y,
          &message.angular_velocity.z};
      *components[axis] = value;
      ImuSample sample = sentinelImu();
      const ImuSample before = sample;

      EXPECT_EQ(
          convertImuMessage(message, sample),
          ImuConversionStatus::kNonFiniteAngularVelocity);
      EXPECT_TRUE(imuEqual(sample, before));
    }
  }
}

// Verifies concurrent calls share no mutable adapter state or partial target.
TEST(InputAdapterTest, ConvertsIndependentMessagesConcurrently) {
  constexpr std::size_t kWorkerCount = 8;
  constexpr std::size_t kIterations = 200;
  StartGate gate(kWorkerCount);
  std::atomic<bool> valid{true};
  std::vector<std::thread> workers;
  workers.reserve(kWorkerCount);

  for (std::size_t worker = 0; worker < kWorkerCount; ++worker) {
    workers.emplace_back([worker, &gate, &valid] {
      gate.arriveAndWait();
      for (std::size_t iteration = 0; iteration < kIterations; ++iteration) {
        if (worker % 2 == 0) {
          auto message = lidarMessage();
          message.points[0].x = static_cast<float>(worker + iteration);
          Mid360Frame frame = sentinelFrame();
          if (iteration % 5 == 0) {
            message.points[1].z =
                std::numeric_limits<float>::quiet_NaN();
            if (convertMid360Message(message, frame) !=
                    Mid360ConversionStatus::kNonFinitePointCoordinate ||
                !framesEqual(frame, sentinelFrame())) {
              valid.store(false, std::memory_order_relaxed);
            }
          } else if (
              convertMid360Message(message, frame) !=
                  Mid360ConversionStatus::kAccepted ||
              frame.points[0].x != static_cast<float>(worker + iteration)) {
            valid.store(false, std::memory_order_relaxed);
          }
          continue;
        }

        auto message = imuMessage();
        message.angular_velocity.y = static_cast<double>(worker + iteration);
        ImuSample sample = sentinelImu();
        if (iteration % 5 == 0) {
          message.linear_acceleration.z =
              std::numeric_limits<double>::infinity();
          if (convertImuMessage(message, sample) !=
                  ImuConversionStatus::kNonFiniteSpecificForce ||
              !imuEqual(sample, sentinelImu())) {
            valid.store(false, std::memory_order_relaxed);
          }
        } else if (
            convertImuMessage(message, sample) !=
                ImuConversionStatus::kAccepted ||
            sample.angular_velocity_rad_per_second[1] !=
                static_cast<double>(worker + iteration)) {
          valid.store(false, std::memory_order_relaxed);
        }
      }
    });
  }

  for (auto& worker : workers) {
    worker.join();
  }
  EXPECT_TRUE(valid.load(std::memory_order_relaxed));
}

// Provides a synchronization-free per-thread workload for race detectors.
TEST(InputAdapterTest, StressAdaptersWithThreadLocalInputsAndOutputs) {
  constexpr std::size_t kWorkerCount = 8;
  constexpr std::size_t kIterations = 5000;
  std::array<unsigned char, kWorkerCount> results{};
  std::vector<std::thread> workers;
  workers.reserve(kWorkerCount);

  for (std::size_t worker = 0; worker < kWorkerCount; ++worker) {
    workers.emplace_back([worker, &results] {
      bool valid = true;
      for (std::size_t iteration = 0; iteration < kIterations; ++iteration) {
        if (worker % 2 == 0) {
          auto message = lidarMessage();
          message.points[0].offset_time =
              static_cast<std::uint32_t>(iteration);
          Mid360Frame frame = sentinelFrame();
          valid = valid &&
              convertMid360Message(message, frame) ==
                  Mid360ConversionStatus::kAccepted &&
              frame.points[0].offset_time == iteration;
        } else {
          auto message = imuMessage();
          message.angular_velocity.x = static_cast<double>(iteration);
          ImuSample sample = sentinelImu();
          valid = valid &&
              convertImuMessage(message, sample) ==
                  ImuConversionStatus::kAccepted &&
              sample.angular_velocity_rad_per_second[0] ==
                  static_cast<double>(iteration);
        }
      }
      results[worker] = valid ? 1U : 0U;
    });
  }

  for (auto& worker : workers) {
    worker.join();
  }
  for (unsigned char result : results) {
    EXPECT_EQ(result, 1U);
  }
}

}  // namespace
