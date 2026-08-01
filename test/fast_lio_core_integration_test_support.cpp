#include "fast_lio_core_integration_test_support.hpp"

#include "fast_lio_core_lifecycle_test_support.hpp"
#include "fast_lio_core_test_access.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <string>
#include <thread>

namespace fast_lio {
namespace core {
namespace test {
namespace {

constexpr double kStateTolerance = 1e-9;
constexpr double kPointTolerance = 1e-6;
constexpr auto kIntegrationTimeout = std::chrono::seconds(5);

// Returns the five mapping views in public product order.
std::array<const MappingPointCloudView*, 5> mappingViews(
    const MappingResult& result) {
  return {
      &result.undistorted_lidar,
      &result.downsampled_lidar,
      &result.undistorted_world,
      &result.downsampled_world,
      &result.undistorted_imu_body};
}

// Returns the five leased views in public product order.
std::array<const PointCloudView*, 5> resultViews(
    const FrameResult& result) {
  return {
      &result.undistorted_lidar,
      &result.downsampled_lidar,
      &result.undistorted_world,
      &result.downsampled_world,
      &result.undistorted_imu_body};
}

// Compares one finite scalar with the frozen absolute/relative tolerance.
void requireNear(
    double actual,
    double expected,
    double tolerance,
    const std::string& field) {
  const double scale = std::max(
      std::abs(actual), std::abs(expected));
  require(
      std::isfinite(actual) &&
          std::isfinite(expected) &&
          std::abs(actual - expected) <=
              tolerance * std::max(1.0, scale),
      "integration result differs at " + field);
}

// Compares every scalar in two fixed-size arrays.
template <typename Actual, typename Expected>
void requireArrayNear(
    const Actual& actual,
    const Expected& expected,
    double tolerance,
    const std::string& field) {
  require(
      actual.size() == expected.size(),
      "integration array size differs at " + field);
  for (std::size_t index = 0; index < actual.size(); ++index) {
    requireNear(
        actual[index],
        expected[index],
        tolerance,
        field + "[" + std::to_string(index) + "]");
  }
}

// Compares a complete public state copy with the synchronous state.
void requireStateMatches(
    const StateSnapshot& actual,
    const MappingStateSnapshot& expected,
    const std::string& field) {
  requireArrayNear(
      actual.position, expected.position,
      kStateTolerance, field + ".position");
  requireArrayNear(
      actual.rotation, expected.rotation,
      kStateTolerance, field + ".rotation");
  requireArrayNear(
      actual.orientation_quaternion,
      expected.orientation_quaternion,
      kStateTolerance,
      field + ".orientation_quaternion");
  requireArrayNear(
      actual.extrinsic_rotation,
      expected.extrinsic_rotation,
      kStateTolerance,
      field + ".extrinsic_rotation");
  requireArrayNear(
      actual.extrinsic_orientation_quaternion,
      expected.extrinsic_orientation_quaternion,
      kStateTolerance,
      field + ".extrinsic_orientation_quaternion");
  requireArrayNear(
      actual.extrinsic_translation,
      expected.extrinsic_translation,
      kStateTolerance,
      field + ".extrinsic_translation");
  requireArrayNear(
      actual.velocity, expected.velocity,
      kStateTolerance, field + ".velocity");
  requireArrayNear(
      actual.gyroscope_bias,
      expected.gyroscope_bias,
      kStateTolerance,
      field + ".gyroscope_bias");
  requireArrayNear(
      actual.accelerometer_bias,
      expected.accelerometer_bias,
      kStateTolerance,
      field + ".accelerometer_bias");
  requireArrayNear(
      actual.gravity, expected.gravity,
      kStateTolerance, field + ".gravity");
  requireArrayNear(
      actual.covariance, expected.covariance,
      kStateTolerance, field + ".covariance");
}

// Compares every exact non-timing mapping statistic.
void requireStatisticsMatch(
    const FrameStatistics& actual,
    const MappingStatistics& expected) {
  require(
      actual.undistorted_point_count ==
              expected.undistorted_point_count &&
          actual.downsampled_point_count ==
              expected.downsampled_point_count &&
          actual.effective_point_count ==
              expected.effective_point_count &&
          actual.measurement_callback_count ==
              expected.measurement_callback_count &&
          actual.no_effective_point_diagnostic_count ==
              expected.no_effective_point_diagnostic_count &&
          actual.map_total_point_count ==
              expected.map_total_point_count &&
          actual.map_valid_point_count ==
              expected.map_valid_point_count &&
          actual.map_total_point_count_before_update ==
              expected.map_total_point_count_before_update &&
          actual.map_valid_point_count_before_update ==
              expected.map_valid_point_count_before_update &&
          actual.inserted_point_count ==
              expected.inserted_point_count &&
          actual.deleted_point_count ==
              expected.deleted_point_count,
      "integration result statistics differ");
}

// Compares all eight PointXYZINormal fields.
void requirePointMatches(
    const PointCloudView::Point& actual,
    const PointCloudView::Point& expected,
    std::size_t product,
    std::size_t point) {
  const std::string field =
      "product[" + std::to_string(product) +
      "].point[" + std::to_string(point) + "]";
  requireNear(actual.x, expected.x, kPointTolerance, field + ".x");
  requireNear(actual.y, expected.y, kPointTolerance, field + ".y");
  requireNear(actual.z, expected.z, kPointTolerance, field + ".z");
  requireNear(
      actual.intensity, expected.intensity,
      kPointTolerance, field + ".intensity");
  requireNear(
      actual.normal_x, expected.normal_x,
      kPointTolerance, field + ".normal_x");
  requireNear(
      actual.normal_y, expected.normal_y,
      kPointTolerance, field + ".normal_y");
  requireNear(
      actual.normal_z, expected.normal_z,
      kPointTolerance, field + ".normal_z");
  requireNear(
      actual.curvature, expected.curvature,
      kPointTolerance, field + ".curvature");
}

// Compares complete PCL-compatible metadata without its container.
void requireMetadataMatches(
    const PointCloudMetadata& actual,
    const MappingCloudMetadata& expected,
    std::size_t product) {
  require(
      actual.sequence == expected.sequence &&
          actual.stamp == expected.stamp &&
          actual.frame_id == expected.frame_id &&
          actual.width == expected.width &&
          actual.height == expected.height &&
          actual.is_dense == expected.is_dense,
      "integration metadata scalar differs for product " +
          std::to_string(product));
  requireArrayNear(
      actual.sensor_origin,
      expected.sensor_origin,
      kPointTolerance,
      "metadata.sensor_origin");
  requireArrayNear(
      actual.sensor_orientation,
      expected.sensor_orientation,
      kPointTolerance,
      "metadata.sensor_orientation");
}

}  // namespace

// Constructs isolated synchronous modules from the same core config.
SynchronousCoreReference::SynchronousCoreReference(
    const FastLioCoreConfig& config)
    : frontend_(config.frontend),
      mapping_(config.mapping) {}

// Transfers one raw LiDAR frame to the synchronous frontend.
PushResult SynchronousCoreReference::pushLidar(
    Mid360Frame frame) {
  return frontend_.pushLidar(std::move(frame));
}

// Copies one raw IMU sample to the synchronous frontend.
PushResult SynchronousCoreReference::pushImu(
    ImuSample sample) {
  return frontend_.pushImu(std::move(sample));
}

// Attempts one frozen synchronous drain and optional mapping call.
std::optional<MappingResult>
SynchronousCoreReference::drain() {
  MeasurementResult measurement =
      frontend_.tryGetMeasurement();
  if (measurement.status != MeasurementStatus::kReady) {
    return std::nullopt;
  }
  MeasurementGroup group =
      std::move(*measurement.measurement);
  if (!first_lidar_time_seconds_.has_value()) {
    first_lidar_time_seconds_ =
        group.lidar_begin_time_seconds;
    return std::nullopt;
  }
  MappingOutputRequest outputs;
  outputs.undistorted_world = true;
  outputs.undistorted_imu_body = true;
  return mapping_.process(
      group, *first_lidar_time_seconds_, outputs);
}

// Moves one callback result into the FIFO.
void IntegrationResultQueue::push(
    FrameResultLease&& lease) {
  std::lock_guard<std::mutex> lock(mutex_);
  leases_.push_back(std::move(lease));
  condition_.notify_all();
}

// Waits for and removes the oldest result with a bounded deadline.
FrameResultLease IntegrationResultQueue::waitAndPop() {
  std::unique_lock<std::mutex> lock(mutex_);
  require(
      condition_.wait_until(
          lock,
          std::chrono::system_clock::now() +
              kIntegrationTimeout,
          [this] { return !leases_.empty(); }),
      "integration result callback timed out");
  FrameResultLease lease = std::move(leases_.front());
  leases_.pop_front();
  return lease;
}

// Returns the current retained result count.
std::size_t IntegrationResultQueue::size() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return leases_.size();
}

// Returns one ten-source-point, nine-output-point mapping frame.
Mid360Frame makeIntegrationMappingFrame(
    double timestamp_seconds) {
  Mid360Frame frame;
  frame.timestamp_seconds = timestamp_seconds;
  frame.points.push_back({});
  std::uint32_t offset_time = 0;
  for (int x = -1; x <= 1; ++x) {
    for (int y = -1; y <= 1; ++y) {
      frame.points.push_back(Mid360Point{
          static_cast<float>(x),
          static_cast<float>(y),
          1.0F,
          static_cast<std::uint8_t>(
              (x + 1) * 3 + y + 2),
          0x10,
          0,
          offset_time});
      offset_time += 5000000;
    }
  }
  return frame;
}

// Waits until the worker settles after one accepted public input.
void waitForIntegrationWorkerCycle(
    std::uint64_t prior_idle_waits) {
  const auto deadline =
      std::chrono::steady_clock::now() +
      kIntegrationTimeout;
  while (testing::workerIdleWaitCount() ==
         prior_idle_waits) {
    require(
        std::chrono::steady_clock::now() < deadline,
        "integration worker cycle timed out");
    std::this_thread::yield();
  }
}

// Deep-copies every non-timing value from one eligible mapping result.
ExpectedFrameResult copyExpectedFrame(
    const MappingResult& result) {
  require(
      result.status == MappingProcessStatus::kUpdated &&
          result.output_eligible &&
          result.propagation.has_value() &&
          result.pre_update_state.has_value() &&
          result.post_update_state.has_value(),
      "synchronous integration reference is incomplete");
  ExpectedFrameResult expected;
  expected.propagation = *result.propagation;
  expected.session_relative_lidar_begin_time_seconds =
      result.session_relative_lidar_begin_time_seconds;
  expected.pre_update_state = *result.pre_update_state;
  expected.post_update_state = *result.post_update_state;
  expected.current_odometry_covariance =
      result.current_odometry_covariance;
  expected.statistics = result.statistics;
  const auto views = mappingViews(result);
  for (std::size_t product = 0;
       product < views.size();
       ++product) {
    expected.points[product].assign(
        views[product]->begin(), views[product]->end());
    expected.metadata[product] = views[product]->metadata;
  }
  return expected;
}

// Compares every scalar, state, covariance, statistic, point, and metadata.
void requireFrameMatches(
    const FrameResult& actual,
    const ExpectedFrameResult& expected,
    std::uint8_t output_mask,
    std::uint64_t expected_session_id) {
  require(
      actual.session_id == expected_session_id &&
          actual.epoch_id == expected.propagation.epoch_id,
      "integration session or epoch differs");
  requireNear(
      actual.lidar_begin_time_seconds,
      expected.propagation.lidar_begin_time_seconds,
      kStateTolerance,
      "lidar_begin_time_seconds");
  requireNear(
      actual.lidar_end_time_seconds,
      expected.propagation.lidar_end_time_seconds,
      kStateTolerance,
      "lidar_end_time_seconds");
  requireNear(
      actual.session_relative_lidar_begin_time_seconds,
      expected.session_relative_lidar_begin_time_seconds,
      kStateTolerance,
      "session_relative_lidar_begin_time_seconds");
  requireStateMatches(
      actual.pre_update_state,
      expected.pre_update_state,
      "pre_update_state");
  requireStateMatches(
      actual.post_update_state,
      expected.post_update_state,
      "post_update_state");
  requireArrayNear(
      actual.current_odometry_covariance,
      expected.current_odometry_covariance,
      kStateTolerance,
      "current_odometry_covariance");
  requireStatisticsMatch(
      actual.statistics, expected.statistics);

  const auto views = resultViews(actual);
  for (std::size_t product = 0;
       product < views.size();
       ++product) {
    const bool selected =
        (output_mask & (1U << product)) != 0;
    if (!selected) {
      require(
          views[product]->empty() &&
              views[product]->data == nullptr,
          "disabled integration product was materialized");
      continue;
    }
    require(
        views[product]->size ==
            expected.points[product].size(),
        "integration product size differs");
    for (std::size_t point = 0;
         point < views[product]->size;
         ++point) {
      requirePointMatches(
          views[product]->data[point],
          expected.points[product][point],
          product,
          point);
    }
    requireMetadataMatches(
        views[product]->metadata,
        expected.metadata[product],
        product);
  }

  const std::array<double, 10> timings{
      actual.timings.preprocessing_seconds,
      actual.timings.imu_and_downsample_seconds,
      actual.timings.matching_seconds,
      actual.timings.jacobian_construction_seconds,
      actual.timings.filter_solve_seconds,
      actual.timings.measurement_update_seconds,
      actual.timings.pre_map_commit_seconds,
      actual.timings.map_incremental_seconds,
      actual.timings.map_delete_seconds,
      actual.timings.total_seconds};
  require(
      std::all_of(
          timings.begin(),
          timings.end(),
          [](double value) {
            return std::isfinite(value) && value >= 0.0;
          }),
      "integration timing observation is invalid");
}

}  // namespace test
}  // namespace core
}  // namespace fast_lio
