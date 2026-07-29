#include "imu_processor_fixture_test.hpp"

#include "imu_processor_fixture_data.hpp"
#include "imu_processor_initialization_test_access.hpp"
#include "imu_processor_test_support.hpp"

#include <cmath>
#include <cstddef>
#include <memory>
#include <optional>
#include <string>

/**
 * Direct replay of the two immutable legacy-equivalence IMU fixtures.
 *
 * The test configures a fresh processor and IKFoM filter from input records,
 * then compares public results and fixed output tables. No legacy prediction
 * expression or point-compensation formula is copied here.
 */
namespace {

using fast_lio::core::ImuFilter;
using fast_lio::core::ImuPoint;
using fast_lio::core::ImuPointCloud;
using fast_lio::core::ImuProcessor;
using fast_lio::core::ImuProcessorInitializationTestAccess;
using fast_lio::core::ImuProcessStatus;
using fast_lio::core::MeasurementGroup;
using fast_lio::test_support::ImuFixtureFilterSnapshot;
using fast_lio::test_support::ImuFixtureProcessorCall;
using fast_lio::test_support::ImuProcessorFixture;
using fast_lio::test_support::initializeFilter;
using fast_lio::test_support::kFixtureEkfTolerance;
using fast_lio::test_support::kFixtureGroupTolerance;
using fast_lio::test_support::kFixturePointTolerance;
using fast_lio::test_support::kFixtureProcessNoiseDimension;
using fast_lio::test_support::kFixtureStateDimension;
using fast_lio::test_support::loadImuProcessorFixture;
using fast_lio::test_support::require;
using fast_lio::test_support::requireResult;

// Relative guard supplements, but does not relax, the confirmed P tolerance.
constexpr double kCovarianceRelativeGuard = 1e-9;

// Converts one fixed row-major fixture rotation to Eigen storage.
Eigen::Matrix3d matrixFromRowMajor(
    const std::array<double, 9>& values) {
  Eigen::Matrix3d matrix;
  for (int row = 0; row < 3; ++row) {
    for (int column = 0; column < 3; ++column) {
      matrix(row, column) =
          values[static_cast<std::size_t>(row * 3 + column)];
    }
  }
  return matrix;
}

// Converts one fixed three-component fixture record to Eigen storage.
Eigen::Vector3d vectorFromArray(
    const std::array<double, 3>& values) {
  return Eigen::Vector3d(values[0], values[1], values[2]);
}

// Compares one finite scalar using an explicitly selected manifest tolerance.
void requireNear(
    double actual,
    double expected,
    double tolerance,
    const std::string& context) {
  require(
      std::isfinite(actual) &&
          std::isfinite(expected) &&
          std::abs(actual - expected) <= tolerance,
      context);
}

// Configures a fresh processor and caller-owned filter from fixture input.
void configureReplay(
    const ImuProcessorFixture& fixture,
    ImuProcessor& processor,
    ImuFilter& filter) {
  processor.setExtrinsic(
      vectorFromArray(fixture.extrinsic_translation),
      matrixFromRowMajor(fixture.extrinsic_rotation_row_major));
  processor.setGyroscopeCovariance(
      vectorFromArray(fixture.gyroscope_covariance));
  processor.setAccelerometerCovariance(
      vectorFromArray(fixture.accelerometer_covariance));
  processor.setGyroscopeBiasCovariance(
      vectorFromArray(fixture.gyroscope_bias_covariance));
  processor.setAccelerometerBiasCovariance(
      vectorFromArray(fixture.accelerometer_bias_covariance));
  processor.setFirstLidarTime(fixture.first_lidar_time_seconds);

  initializeFilter(filter);
  state_ikfom state = filter.get_x();
  state.pos = vectorFromArray(fixture.initial_filter.position);
  state.rot =
      matrixFromRowMajor(fixture.initial_filter.rotation_row_major);
  state.offset_R_L_I = matrixFromRowMajor(
      fixture.initial_filter.extrinsic_rotation_row_major);
  state.offset_T_L_I =
      vectorFromArray(fixture.initial_filter.extrinsic_translation);
  state.vel = vectorFromArray(fixture.initial_filter.velocity);
  state.bg =
      vectorFromArray(fixture.initial_filter.gyroscope_bias);
  state.ba =
      vectorFromArray(fixture.initial_filter.accelerometer_bias);
  state.grav = S2(vectorFromArray(fixture.initial_filter.gravity));
  filter.change_x(state);

  ImuFilter::cov covariance = ImuFilter::cov::Zero();
  for (std::size_t row = 0; row < kFixtureStateDimension; ++row) {
    for (std::size_t column = 0;
         column < kFixtureStateDimension;
         ++column) {
      covariance(
          static_cast<int>(row),
          static_cast<int>(column)) =
          fixture.initial_filter.covariance_row_major[
              row * kFixtureStateDimension + column];
    }
  }
  filter.change_P(covariance);
}

// Verifies that the processor's fixed Q source matches the fixture input.
void compareProcessNoise(
    const ImuProcessorFixture& fixture) {
  const auto actual = process_noise_cov();
  for (std::size_t row = 0;
       row < kFixtureProcessNoiseDimension;
       ++row) {
    for (std::size_t column = 0;
         column < kFixtureProcessNoiseDimension;
         ++column) {
      const double expected = row == column
          ? fixture.process_noise_diagonal[row]
          : 0.0;
      requireNear(
          actual(static_cast<int>(row), static_cast<int>(column)),
          expected,
          kFixtureEkfTolerance,
          fixture.case_name + ": process noise");
    }
  }
}

// Compares all named state fields and all 529 covariance entries.
void compareFilter(
    const ImuFilter& actual,
    const ImuFixtureFilterSnapshot& expected,
    const std::string& context) {
  const state_ikfom state = actual.get_x();
  const Eigen::Matrix3d rotation = state.rot.toRotationMatrix();
  const Eigen::Matrix3d extrinsic_rotation =
      state.offset_R_L_I.toRotationMatrix();
  for (int axis = 0; axis < 3; ++axis) {
    const std::size_t index = static_cast<std::size_t>(axis);
    requireNear(
        state.pos[axis],
        expected.position[index],
        kFixtureEkfTolerance,
        context + " position");
    requireNear(
        state.offset_T_L_I[axis],
        expected.extrinsic_translation[index],
        kFixtureEkfTolerance,
        context + " extrinsic translation");
    requireNear(
        state.vel[axis],
        expected.velocity[index],
        kFixtureEkfTolerance,
        context + " velocity");
    requireNear(
        state.bg[axis],
        expected.gyroscope_bias[index],
        kFixtureEkfTolerance,
        context + " gyroscope bias");
    requireNear(
        state.ba[axis],
        expected.accelerometer_bias[index],
        kFixtureEkfTolerance,
        context + " accelerometer bias");
    requireNear(
        state.grav[axis],
        expected.gravity[index],
        kFixtureEkfTolerance,
        context + " gravity");
    for (int column = 0; column < 3; ++column) {
      const std::size_t flat = static_cast<std::size_t>(
          axis * 3 + column);
      requireNear(
          rotation(axis, column),
          expected.rotation_row_major[flat],
          kFixtureEkfTolerance,
          context + " rotation");
      requireNear(
          extrinsic_rotation(axis, column),
          expected.extrinsic_rotation_row_major[flat],
          kFixtureEkfTolerance,
          context + " extrinsic rotation");
    }
  }

  const ImuFilter::cov covariance = actual.get_P();
  for (std::size_t row = 0; row < kFixtureStateDimension; ++row) {
    for (std::size_t column = 0;
         column < kFixtureStateDimension;
         ++column) {
      const double actual_value =
          covariance(static_cast<int>(row), static_cast<int>(column));
      const double expected_value =
          expected.covariance_row_major[
              row * kFixtureStateDimension + column];
      requireNear(
          actual_value,
          expected_value,
          kFixtureEkfTolerance,
          context + " covariance row " +
              std::to_string(row) + " column " +
              std::to_string(column));
      if (expected_value != 0.0) {
        require(
            actual_value != 0.0 &&
                std::signbit(actual_value) ==
                    std::signbit(expected_value) &&
                std::abs(actual_value - expected_value) /
                        std::abs(expected_value) <=
                    kCovarianceRelativeGuard,
            context + " covariance nonzero coupling row " +
                std::to_string(row) + " column " +
                std::to_string(column));
      }
    }
  }
}

// Compares every semantic PointXYZINormal field in fixed output order.
void comparePoint(
    const ImuPoint& actual,
    const ImuPoint& expected,
    bool coordinates_exact,
    const std::string& context) {
  if (coordinates_exact) {
    require(
        actual.x == expected.x &&
            actual.y == expected.y &&
            actual.z == expected.z,
        context + " coordinates");
  } else {
    requireNear(
        actual.x, expected.x, kFixturePointTolerance,
        context + " x");
    requireNear(
        actual.y, expected.y, kFixturePointTolerance,
        context + " y");
    requireNear(
        actual.z, expected.z, kFixturePointTolerance,
        context + " z");
  }
  require(
      actual.intensity == expected.intensity &&
          actual.normal_x == expected.normal_x &&
          actual.normal_y == expected.normal_y &&
          actual.normal_z == expected.normal_z &&
          actual.curvature == expected.curvature,
      context + " preserved semantic fields");
}

// Compares complete point contents and all semantic PCL cloud metadata.
void compareCloud(
    const ImuPointCloud& actual,
    const ImuPointCloud& expected,
    bool coordinates_exact,
    const std::string& context) {
  require(
      actual.points.size() == expected.points.size(),
      context + " point count");
  require(
      actual.header.seq == expected.header.seq &&
          actual.header.stamp == expected.header.stamp &&
          actual.header.frame_id == expected.header.frame_id,
      context + " header");
  require(
      actual.width == expected.width &&
          actual.height == expected.height &&
          actual.is_dense == expected.is_dense,
      context + " dimensions or density");
  require(
      actual.sensor_origin_.isApprox(
          expected.sensor_origin_, 0.0F) &&
          actual.sensor_orientation_.coeffs().isApprox(
              expected.sensor_orientation_.coeffs(), 0.0F),
      context + " sensor pose metadata");
  for (std::size_t index = 0; index < actual.points.size(); ++index) {
    comparePoint(
        actual.points[index],
        expected.points[index],
        coordinates_exact,
        context + " point " + std::to_string(index));
  }
}

// Verifies one successful call committed its exact input tail and frame end.
void compareCommittedAnchors(
    const ImuProcessor& processor,
    const ImuFixtureProcessorCall& call,
    const std::string& context) {
  const auto snapshot =
      ImuProcessorInitializationTestAccess::snapshot(processor);
  require(
      snapshot.last_imu.has_value() &&
          snapshot.last_lidar_end_time_seconds.has_value() &&
          !call.imu_samples.empty(),
      context + " anchor validity");
  const auto& actual = *snapshot.last_imu;
  const auto& expected = call.imu_samples.back();
  requireNear(
      actual.sample.raw_timestamp_seconds,
      expected.sample.raw_timestamp_seconds,
      kFixtureGroupTolerance,
      context + " retained raw IMU time");
  requireNear(
      actual.corrected_timestamp_seconds,
      expected.corrected_timestamp_seconds,
      kFixtureGroupTolerance,
      context + " retained corrected IMU time");
  for (std::size_t axis = 0; axis < 3; ++axis) {
    requireNear(
        actual.sample.linear_acceleration[axis],
        expected.sample.linear_acceleration[axis],
        kFixtureGroupTolerance,
        context + " retained acceleration");
    requireNear(
        actual.sample.angular_velocity[axis],
        expected.sample.angular_velocity[axis],
        kFixtureGroupTolerance,
        context + " retained angular velocity");
  }
  require(
      *snapshot.last_lidar_end_time_seconds ==
          call.lidar_end_time_seconds,
      context + " retained LiDAR end");
}

// Replays one fixed case through only the real internal IMU processor.
void replayFixture(const std::string& case_name) {
  const ImuProcessorFixture fixture =
      loadImuProcessorFixture(case_name);
  ImuProcessor processor;
  ImuFilter filter;
  configureReplay(fixture, processor, filter);
  compareProcessNoise(fixture);
  compareFilter(
      filter,
      fixture.expected_startup_filter,
      case_name + " startup");
  require(
      ImuProcessorInitializationTestAccess::snapshot(processor)
              .first_lidar_time_seconds ==
          fixture.first_lidar_time_seconds,
      case_name + ": first LiDAR time");

  for (std::size_t call_index = 0;
       call_index < fixture.calls.size();
       ++call_index) {
    const ImuFixtureProcessorCall& call = fixture.calls[call_index];
    MeasurementGroup group{
        call.epoch_id,
        call.lidar_begin_time_seconds,
        call.lidar_end_time_seconds,
        std::make_unique<ImuPointCloud>(call.input_cloud),
        call.imu_samples};
    ImuPointCloud output;
    const std::string context =
        case_name + " call " +
        std::to_string(call.processor_call_index);
    const auto result = processor.process(group, filter, output);
    const std::optional<double> expected_end =
        call.expected_status == ImuProcessStatus::kPropagatedToEnd
        ? std::optional<double>(call.lidar_end_time_seconds)
        : std::nullopt;
    const bool expected_initialization_completed =
        call.expected_status == ImuProcessStatus::kInitializing &&
        call_index + 1 < fixture.calls.size() &&
        fixture.calls[call_index + 1].expected_status ==
            ImuProcessStatus::kPropagatedToEnd;
    requireResult(
        result,
        call.expected_status,
        expected_end,
        context,
        expected_initialization_completed);
    compareFilter(filter, call.expected_filter, context);
    compareCloud(
        output,
        call.expected_output,
        false,
        context + " output");
    compareCloud(
        *group.lidar,
        call.input_cloud,
        true,
        context + " input");
    compareCommittedAnchors(processor, call, context);
  }
}

}  // namespace

// Replays both immutable task-1.2 legacy-equivalence processor fixtures.
void verifyImuProcessorFixtureEquivalence() {
  replayFixture("legacy_stationary_initialization");
  replayFixture("legacy_motion_nonidentity_extrinsic");
}
