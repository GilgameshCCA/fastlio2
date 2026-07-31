#include "imu_processor_propagation_test.hpp"

#include "imu_processor_fault_test_access.hpp"
#include "imu_processor_initialization_test_access.hpp"
#include "imu_processor_test_support.hpp"

#include <array>
#include <cstddef>
#include <limits>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace {

using fast_lio::core::ImuFilter;
using fast_lio::core::ImuPoint;
using fast_lio::core::ImuPointCloud;
using fast_lio::core::ImuProcessor;
using fast_lio::core::ImuProcessorFaultTestAccess;
using fast_lio::core::ImuProcessorInitializationTestAccess;
using fast_lio::core::ImuProcessStatus;
using fast_lio::core::GroupedImuSample;
using fast_lio::core::MeasurementGroup;
using fast_lio::test_support::initializeFilter;
using fast_lio::test_support::makeGroup;
using fast_lio::test_support::makeImu;
using fast_lio::test_support::require;
using fast_lio::test_support::requireFiltersEqual;
using fast_lio::test_support::requireInitializationSnapshotsEqual;
using fast_lio::test_support::requireNear;
using fast_lio::test_support::requireOutputSentinel;
using fast_lio::test_support::requireProcessorSnapshotsEqual;
using fast_lio::test_support::requireResult;
using fast_lio::test_support::setOutputSentinel;
using fast_lio::test_support::snapshotProcessor;

// Drives one fresh processor through the ten D2-6 initialization groups.
void prepareForPropagation(
    ImuProcessor& processor,
    ImuFilter& filter,
    ImuPointCloud& output,
    double final_imu_time_seconds = 0.1) {
  initializeFilter(filter);
  setOutputSentinel(output);
  for (int index = 1; index <= 10; ++index) {
    const double end_time = 0.01 * index;
    const double imu_time =
        index == 10 ? final_imu_time_seconds : end_time;
    const MeasurementGroup group = makeGroup(
        end_time - 0.01,
        end_time,
        {makeImu(imu_time, {0.0, 0.0, -9.81})});
    requireResult(
        processor.process(group, filter, output),
        ImuProcessStatus::kInitializing,
        std::nullopt,
        "propagation preparation",
        index == 10);
    requireOutputSentinel(
        output, "propagation preparation changed output");
  }

  const auto snapshot =
      ImuProcessorInitializationTestAccess::snapshot(processor);
  require(
      !snapshot.needs_initialization &&
          snapshot.last_imu.has_value() &&
          snapshot.last_imu->corrected_timestamp_seconds ==
              final_imu_time_seconds &&
          snapshot.last_lidar_end_time_seconds == 0.1,
      "propagation preparation did not establish anchors");
}

// Populates both reusable caches without advancing the established anchors.
void populatePropagationCaches(
    ImuProcessor& processor,
    ImuFilter& filter,
    ImuPointCloud& output) {
  MeasurementGroup warm_group = makeGroup(
      0.1,
      0.1,
      {makeImu(0.1, {0.0, 0.0, -9.81})});
  setOutputSentinel(*warm_group.lidar);
  warm_group.lidar->front().curvature = 0.0F;
  requireResult(
      processor.process(warm_group, filter, output),
      ImuProcessStatus::kPropagatedToEnd,
      0.1,
      "propagation cache preparation");
  const auto warm_snapshot = snapshotProcessor(processor);
  require(
      warm_snapshot.storage.imu_pose_size == 2 &&
          warm_snapshot.storage.output_point_size == 1,
      "propagation cache preparation did not populate both buffers");
  setOutputSentinel(output);
}

// Captures one filter in an independently initialized comparison object.
void captureFilter(
    const ImuFilter& source,
    ImuFilter& destination) {
  initializeFilter(destination);
  state_ikfom state = source.get_x();
  ImuFilter::cov covariance = source.get_P();
  destination.change_x(state);
  destination.change_P(covariance);
}

// Builds one explicit task-4.3 Q matrix in the required block order.
Eigen::Matrix<double, 12, 12> makePredictionNoise(
    const Eigen::Vector3d& gyroscope_covariance,
    const Eigen::Vector3d& accelerometer_covariance,
    const Eigen::Vector3d& gyroscope_bias_covariance,
    const Eigen::Vector3d& accelerometer_bias_covariance) {
  Eigen::Matrix<double, 12, 12> noise = process_noise_cov();
  noise.block<3, 3>(0, 0).diagonal() =
      gyroscope_covariance;
  noise.block<3, 3>(3, 3).diagonal() =
      accelerometer_covariance;
  noise.block<3, 3>(6, 6).diagonal() =
      gyroscope_bias_covariance;
  noise.block<3, 3>(9, 9).diagonal() =
      accelerometer_bias_covariance;
  return noise;
}

// Runs the two old-order predict calls for one known single-sample pair.
void predictReference(
    ImuFilter& filter,
    const input_ikfom& input,
    Eigen::Matrix<double, 12, 12> noise,
    double interval_time_step,
    double frame_end_time_step) {
  filter.predict(interval_time_step, noise, input);
  filter.predict(frame_end_time_step, noise, input);
}

// Proves one propagation preflight fault leaves all caller and owned state.
void requirePropagationFaultIsAtomic(
    MeasurementGroup group,
    const std::string& message,
    double retained_imu_time_seconds = 0.1,
    bool populate_caches = true) {
  ImuProcessor processor;
  ImuFilter filter;
  ImuPointCloud output;
  prepareForPropagation(
      processor, filter, output, retained_imu_time_seconds);
  if (populate_caches) {
    populatePropagationCaches(processor, filter, output);
  }
  const auto processor_before = snapshotProcessor(processor);
  ImuFilter filter_before;
  captureFilter(filter, filter_before);

  requireResult(
      processor.process(group, filter, output),
      ImuProcessStatus::kFault,
      std::nullopt,
      message);
  requireFiltersEqual(filter, filter_before, message + " changed EKF");
  requireProcessorSnapshotsEqual(
      snapshotProcessor(processor),
      processor_before,
      message + " changed processor");
  requireOutputSentinel(output, message + " changed output");
}

using AnchorFaultMutation = void (*)(ImuProcessor&);

// Injects one impossible anchor state and proves process() rejects it.
void requireMissingAnchorFaultIsAtomic(
    AnchorFaultMutation mutate,
    const std::string& message) {
  ImuProcessor processor;
  ImuFilter filter;
  ImuPointCloud output;
  prepareForPropagation(processor, filter, output);
  populatePropagationCaches(processor, filter, output);
  mutate(processor);
  const auto processor_before = snapshotProcessor(processor);
  ImuFilter filter_before;
  captureFilter(filter, filter_before);

  const MeasurementGroup group = makeGroup(
      0.1,
      0.11,
      {makeImu(0.105, {0.0, 0.0, -9.81})});
  requireResult(
      processor.process(group, filter, output),
      ImuProcessStatus::kFault,
      std::nullopt,
      message);
  requireFiltersEqual(filter, filter_before, message + " changed EKF");
  requireProcessorSnapshotsEqual(
      snapshotProcessor(processor),
      processor_before,
      message + " changed injected processor state");
  requireOutputSentinel(output, message + " changed output");
}

// Verifies either absent propagation anchor produces an atomic fault.
void verifyMissingAnchorFaults() {
  requireMissingAnchorFaultIsAtomic(
      ImuProcessorFaultTestAccess::clearLastImu,
      "missing retained IMU anchor");
  requireMissingAnchorFaultIsAtomic(
      ImuProcessorFaultTestAccess::clearLastLidarEndTime,
      "missing LiDAR-end anchor");
}

// Verifies one current IMU can pair with the retained sample on an empty cloud.
void verifySingleSampleAndEmptyCloud() {
  ImuProcessor processor;
  ImuFilter filter;
  ImuPointCloud output;
  const Eigen::Vector3d gyroscope_covariance(
      0.011, 0.012, 0.013);
  const Eigen::Vector3d accelerometer_covariance(
      0.021, 0.022, 0.023);
  const Eigen::Vector3d gyroscope_bias_covariance(
      0.00031, 0.00032, 0.00033);
  const Eigen::Vector3d accelerometer_bias_covariance(
      0.00041, 0.00042, 0.00043);
  processor.setGyroscopeCovariance(gyroscope_covariance);
  processor.setAccelerometerCovariance(
      accelerometer_covariance);
  processor.setGyroscopeBiasCovariance(
      gyroscope_bias_covariance);
  processor.setAccelerometerBiasCovariance(
      accelerometer_bias_covariance);
  prepareForPropagation(processor, filter, output);
  MeasurementGroup group = makeGroup(
      0.1,
      0.11,
      {makeImu(
          0.105,
          {0.2, -0.1, -9.7},
          {0.01, -0.02, 0.03})});
  group.lidar->header.seq = 91;
  group.lidar->header.stamp = 123456;
  group.lidar->header.frame_id = "empty_propagation";
  group.lidar->width = 0;
  group.lidar->height = 0;
  group.lidar->is_dense = false;
  group.lidar->sensor_origin_ =
      Eigen::Vector4f(0.5F, -0.25F, 1.25F, 1.0F);
  group.lidar->sensor_orientation_ =
      Eigen::Quaternionf(0.5F, 0.5F, -0.5F, 0.5F);
  ImuFilter expected_filter;
  captureFilter(filter, expected_filter);
  const auto preparation_snapshot =
      ImuProcessorInitializationTestAccess::snapshot(processor);
  input_ikfom expected_input;
  expected_input.acc = Eigen::Vector3d(
      0.5 * (0.0 + 0.2),
      0.5 * (0.0 + -0.1),
      0.5 * (-9.81 + -9.7));
  expected_input.acc =
      expected_input.acc * 9.81 /
      preparation_snapshot.mean_acceleration.norm();
  expected_input.gyro = Eigen::Vector3d(
      0.5 * (0.0 + 0.01),
      0.5 * (0.0 + -0.02),
      0.5 * (0.0 + 0.03));
  predictReference(
      expected_filter,
      expected_input,
      makePredictionNoise(
          gyroscope_covariance,
          accelerometer_covariance,
          gyroscope_bias_covariance,
          accelerometer_bias_covariance),
      0.105 - 0.1,
      0.11 - 0.105);

  requireResult(
      processor.process(group, filter, output),
      ImuProcessStatus::kPropagatedToEnd,
      0.11,
      "single-sample empty-cloud propagation");
  require(
      output.empty() &&
          output.header.seq == 91 &&
          output.header.stamp == 123456 &&
          output.header.frame_id == "empty_propagation" &&
          output.width == 0 &&
          output.height == 0 &&
          !output.is_dense &&
          output.sensor_origin_.isApprox(
              Eigen::Vector4f(0.5F, -0.25F, 1.25F, 1.0F), 0.0F) &&
          output.sensor_orientation_.coeffs().isApprox(
              Eigen::Quaternionf(
                  0.5F, 0.5F, -0.5F, 0.5F).coeffs(),
              0.0F),
      "empty-cloud propagation changed metadata");
  const auto snapshot =
      ImuProcessorInitializationTestAccess::snapshot(processor);
  require(
      snapshot.last_imu.has_value() &&
          snapshot.last_imu->corrected_timestamp_seconds == 0.105 &&
      snapshot.last_lidar_end_time_seconds == 0.11,
      "empty-cloud propagation did not commit anchors");
  requireFiltersEqual(
      filter,
      expected_filter,
      "single-sample propagation changed X/P");
}

// Verifies an equal retained/current timestamp is a legal integration pair.
void verifyZeroTimeStep() {
  ImuProcessor processor;
  ImuFilter filter;
  ImuPointCloud output;
  prepareForPropagation(processor, filter, output);
  ImuFilter expected_filter;
  captureFilter(filter, expected_filter);
  GroupedImuSample current = makeImu(
      0.1,
      {0.2, -0.4, -9.5},
      {0.1, -0.2, 0.3});
  current.sample.raw_timestamp_seconds = 7.25;
  const MeasurementGroup group =
      makeGroup(0.1, 0.1, {current});
  const auto preparation_snapshot =
      ImuProcessorInitializationTestAccess::snapshot(processor);
  input_ikfom expected_input;
  expected_input.acc = Eigen::Vector3d(
      0.5 * (0.0 + 0.2),
      0.5 * (0.0 + -0.4),
      0.5 * (-9.81 + -9.5));
  expected_input.acc =
      expected_input.acc * 9.81 /
      preparation_snapshot.mean_acceleration.norm();
  expected_input.gyro = Eigen::Vector3d(
      0.5 * (0.0 + 0.1),
      0.5 * (0.0 + -0.2),
      0.5 * (0.0 + 0.3));
  predictReference(
      expected_filter,
      expected_input,
      makePredictionNoise(
          Eigen::Vector3d::Constant(0.1),
          Eigen::Vector3d::Constant(0.1),
          Eigen::Vector3d::Constant(0.0001),
          Eigen::Vector3d::Constant(0.0001)),
      0.0,
      0.0);

  requireResult(
      processor.process(group, filter, output),
      ImuProcessStatus::kPropagatedToEnd,
      0.1,
      "zero-dt propagation");
  require(output.empty(), "zero-dt propagation did not replace output");
  requireFiltersEqual(
      filter, expected_filter, "zero-dt propagation changed X/P");
  const auto snapshot =
      ImuProcessorInitializationTestAccess::snapshot(processor);
  require(
      snapshot.last_imu.has_value() &&
          snapshot.last_imu->sample.raw_timestamp_seconds == 7.25 &&
          snapshot.last_imu->corrected_timestamp_seconds == 0.1 &&
          snapshot.last_imu->sample.specific_force_g ==
              current.sample.specific_force_g &&
          snapshot.last_imu->sample.angular_velocity_rad_per_second ==
              current.sample.angular_velocity_rad_per_second &&
          snapshot.last_lidar_end_time_seconds == 0.1,
      "zero-dt propagation did not commit the distinct tail");
  requireNear(
      snapshot.last_angular_velocity[0],
      0.05,
      "zero-dt angular velocity x");
  requireNear(
      snapshot.last_angular_velocity[1],
      -0.1,
      "zero-dt angular velocity y");
  requireNear(
      snapshot.last_angular_velocity[2],
      0.15,
      "zero-dt angular velocity z");
  requireNear(
      snapshot.last_scaled_acceleration[0],
      0.1,
      "zero-dt acceleration x");
  requireNear(
      snapshot.last_scaled_acceleration[1],
      -0.2,
      "zero-dt acceleration y");
  requireNear(
      snapshot.last_scaled_acceleration[2],
      0.154,
      "zero-dt acceleration z");
}

// Verifies no interval, future input, and corrected-time rollback are faults.
void verifyInvalidIntervals() {
  requirePropagationFaultIsAtomic(
      makeGroup(
          0.1,
          0.11,
          {makeImu(0.099, {0.0, 0.0, -9.81})}),
      "missing integration interval",
      0.095,
      false);
  requirePropagationFaultIsAtomic(
      makeGroup(
          0.1,
          0.11,
          {makeImu(0.12, {0.0, 0.0, -9.81})}),
      "IMU later than LiDAR end");
  requirePropagationFaultIsAtomic(
      makeGroup(
          0.1,
          0.11,
          {
              makeImu(0.105, {0.0, 0.0, -9.81}),
              makeImu(0.104, {0.0, 0.0, -9.81}),
          }),
      "decreasing corrected IMU time");

  MeasurementGroup non_finite_point = makeGroup(
      0.1,
      0.11,
      {makeImu(0.105, {0.0, 0.0, -9.81})});
  ImuPoint invalid_point{};
  invalid_point.normal_y =
      std::numeric_limits<float>::quiet_NaN();
  non_finite_point.lidar->push_back(invalid_point);
  requirePropagationFaultIsAtomic(
      std::move(non_finite_point),
      "non-finite propagation point");

  MeasurementGroup non_finite_metadata = makeGroup(
      0.1,
      0.11,
      {makeImu(0.105, {0.0, 0.0, -9.81})});
  non_finite_metadata.lidar->sensor_origin_[2] =
      std::numeric_limits<float>::infinity();
  requirePropagationFaultIsAtomic(
      std::move(non_finite_metadata),
      "non-finite propagation metadata");
}

// Verifies equal curvature keys preserve their original relative order.
void verifyStablePointOrder() {
  ImuProcessor processor;
  ImuFilter filter;
  ImuPointCloud output;
  prepareForPropagation(processor, filter, output);
  MeasurementGroup group = makeGroup(
      0.1,
      0.11,
      {
          makeImu(0.105, {0.1, -0.2, -9.7}, {0.02, 0.01, -0.03}),
          makeImu(0.11, {0.2, -0.1, -9.6}, {0.03, 0.02, -0.01}),
      });
  std::vector<int> expected_ids;
  for (int index = 0; index < 32; ++index) {
    ImuPoint point{};
    point.x = 1.0F + static_cast<float>(index) * 0.01F;
    point.y = -0.25F;
    point.z = 0.5F;
    point.intensity = static_cast<float>(index);
    point.normal_x = static_cast<float>(index) + 0.1F;
    point.normal_y = static_cast<float>(index) + 0.2F;
    point.normal_z = static_cast<float>(index) + 0.3F;
    point.curvature = index % 3 == 0 ? 0.0F : 1.0F;
    group.lidar->push_back(point);
  }
  for (int index = 0; index < 32; ++index) {
    if (index % 3 == 0) {
      expected_ids.push_back(index);
    }
  }
  for (int index = 0; index < 32; ++index) {
    if (index % 3 != 0) {
      expected_ids.push_back(index);
    }
  }

  requireResult(
      processor.process(group, filter, output),
      ImuProcessStatus::kPropagatedToEnd,
      0.11,
      "stable point order");
  require(
      output.points.size() == expected_ids.size(),
      "stable point order changed point count");
  for (std::size_t index = 0; index < output.points.size(); ++index) {
    const ImuPoint& point = output.points[index];
    const int identity = expected_ids[index];
    const float expected_curvature =
        identity % 3 == 0 ? 0.0F : 1.0F;
    require(
        point.intensity == static_cast<float>(identity) &&
            point.normal_x == static_cast<float>(identity) + 0.1F &&
            point.normal_y == static_cast<float>(identity) + 0.2F &&
            point.normal_z == static_cast<float>(identity) + 0.3F &&
            point.curvature == expected_curvature,
        "stable sort changed point identity or semantic fields");
  }
}

// Verifies a candidate-prediction overflow does not commit caller state.
void verifyCandidatePredictionFault() {
  ImuProcessor processor;
  ImuFilter filter;
  ImuPointCloud output;
  prepareForPropagation(processor, filter, output);
  state_ikfom state = filter.get_x();
  state.pos[0] = std::numeric_limits<double>::max();
  state.vel[0] = std::numeric_limits<double>::max();
  filter.change_x(state);
  const auto processor_before =
      ImuProcessorInitializationTestAccess::snapshot(processor);
  ImuFilter filter_before;
  captureFilter(filter, filter_before);

  const MeasurementGroup group = makeGroup(
      0.1,
      0.11,
      {makeImu(0.105, {0.0, 0.0, -9.81})});
  requireResult(
      processor.process(group, filter, output),
      ImuProcessStatus::kFault,
      std::nullopt,
      "candidate prediction overflow");
  requireFiltersEqual(
      filter, filter_before, "candidate overflow changed EKF");
  requireInitializationSnapshotsEqual(
      ImuProcessorInitializationTestAccess::snapshot(processor),
      processor_before,
      "candidate overflow changed committed processor state");
  requireOutputSentinel(
      output, "candidate overflow changed caller output");
}

// Verifies finite double compensation outside float range is rejected.
void verifyCompensationNarrowingFault() {
  ImuProcessor processor;
  ImuFilter filter;
  ImuPointCloud output;
  prepareForPropagation(processor, filter, output);
  state_ikfom state = filter.get_x();
  state.vel[0] = 1.0e41;
  filter.change_x(state);
  const auto processor_before =
      ImuProcessorInitializationTestAccess::snapshot(processor);
  ImuFilter filter_before;
  captureFilter(filter, filter_before);

  MeasurementGroup group = makeGroup(
      0.1,
      0.11,
      {makeImu(0.11, {0.0, 0.0, -9.81})});
  ImuPoint point{};
  point.x = 1.0F;
  point.curvature = 5.0F;
  group.lidar->push_back(point);
  requireResult(
      processor.process(group, filter, output),
      ImuProcessStatus::kFault,
      std::nullopt,
      "compensation float-range overflow");
  requireFiltersEqual(
      filter, filter_before, "compensation overflow changed EKF");
  requireInitializationSnapshotsEqual(
      ImuProcessorInitializationTestAccess::snapshot(processor),
      processor_before,
      "compensation overflow changed committed processor state");
  requireOutputSentinel(
      output, "compensation overflow changed caller output");
}

}  // namespace

// Verifies task-4.3 propagation boundary and D2-8 sorting behavior.
void verifyImuProcessorPropagationBoundaries() {
  verifyMissingAnchorFaults();
  verifySingleSampleAndEmptyCloud();
  verifyZeroTimeStep();
  verifyInvalidIntervals();
  verifyStablePointOrder();
  verifyCandidatePredictionFault();
  verifyCompensationNarrowingFault();
}
