#include "imu_processor_initialization_test.hpp"

#include "imu_processor_initialization_test_access.hpp"
#include "imu_processor_test_support.hpp"

#include <optional>
#include <type_traits>
#include <utility>

namespace {

using fast_lio::core::ImuFilter;
using fast_lio::core::ImuPoint;
using fast_lio::core::ImuPointCloud;
using fast_lio::core::ImuProcessorInitializationTestAccess;
using fast_lio::core::ImuProcessResult;
using fast_lio::core::ImuProcessStatus;
using fast_lio::core::ImuProcessor;
using fast_lio::core::MeasurementGroup;
using fast_lio::test_support::initializeFilter;
using fast_lio::test_support::kTolerance;
using fast_lio::test_support::makeGoldenInitializationGroup;
using fast_lio::test_support::makeGroup;
using fast_lio::test_support::makeImu;
using fast_lio::test_support::require;
using fast_lio::test_support::requireNear;
using fast_lio::test_support::requireOutputSentinel;
using fast_lio::test_support::requireResult;
using fast_lio::test_support::setOutputSentinel;

// Builds one nonempty stationary group for the task-4.2 result-state smoke.
MeasurementGroup makePropagationSmokeGroup(
    double begin_time_seconds,
    double end_time_seconds) {
  MeasurementGroup group = makeGroup(
      begin_time_seconds,
      end_time_seconds,
      {makeImu(end_time_seconds, {0.0, 0.0, -9.81})});
  ImuPoint point{};
  point.curvature = 0.0F;
  group.lidar->push_back(point);
  return group;
}

// Verifies every deterministic process-first initialization default.
void verifyInitializationDefaults() {
  const ImuProcessor processor;
  const auto snapshot =
      ImuProcessorInitializationTestAccess::snapshot(processor);
  require(
      snapshot.mean_acceleration.isApprox(
          Eigen::Vector3d(0.0, 0.0, -1.0), 0.0) &&
          snapshot.mean_angular_velocity.isZero(0.0) &&
          snapshot.last_angular_velocity.isZero(0.0) &&
          snapshot.last_scaled_acceleration.isZero(0.0),
      "initial processor vector defaults");
  require(
      snapshot.accelerometer_covariance.isConstant(0.1) &&
          snapshot.gyroscope_covariance.isConstant(0.1) &&
          snapshot.configured_accelerometer_covariance.isConstant(0.1) &&
          snapshot.configured_gyroscope_covariance.isConstant(0.1) &&
          snapshot.gyroscope_bias_covariance.isConstant(0.0001) &&
          snapshot.accelerometer_bias_covariance.isConstant(0.0001),
      "initial processor covariance defaults");
  require(
      snapshot.sample_count == 1 &&
          snapshot.needs_initialization &&
          !snapshot.last_imu.has_value() &&
          !snapshot.last_lidar_end_time_seconds.has_value(),
      "initial processor bookkeeping defaults");
}

// Detects an accidental lowercase runtime-reset entry point.
template <typename Processor, typename = void>
struct HasLowercaseReset : std::false_type {};

// Specializes when a public reset() call becomes available.
template <typename Processor>
struct HasLowercaseReset<
    Processor,
    std::void_t<decltype(std::declval<Processor&>().reset())>>
    : std::true_type {};

// Detects an accidental legacy-style runtime-reset entry point.
template <typename Processor, typename = void>
struct HasLegacyReset : std::false_type {};

// Specializes when a public Reset() call becomes available.
template <typename Processor>
struct HasLegacyReset<
    Processor,
    std::void_t<decltype(std::declval<Processor&>().Reset())>>
    : std::true_type {};

// Detects the orphan first-LiDAR-time setter removed by the review fix.
template <typename Processor, typename = void>
struct HasFirstLidarTimeSetter : std::false_type {};

// Specializes when the public orphan setter is still available.
template <typename Processor>
struct HasFirstLidarTimeSetter<
    Processor,
    std::void_t<decltype(
        std::declval<Processor&>().setFirstLidarTime(0.0))>>
    : std::true_type {};

// Verifies the first I group against a fixed state and covariance golden.
void verifyFirstInitializationGolden() {
  ImuProcessor processor;
  Eigen::Matrix3d extrinsic_rotation;
  extrinsic_rotation <<
      0.0, -1.0, 0.0,
      1.0, 0.0, 0.0,
      0.0, 0.0, 1.0;
  processor.setExtrinsic(
      Eigen::Vector3d(0.5, -0.25, 1.25),
      extrinsic_rotation);
  ImuFilter filter;
  initializeFilter(filter);
  Eigen::Matrix3d body_rotation;
  body_rotation <<
      1.0, 0.0, 0.0,
      0.0, 0.0, -1.0,
      0.0, 1.0, 0.0;
  state_ikfom prior_state = filter.get_x();
  prior_state.pos = Eigen::Vector3d(4.0, 5.0, 6.0);
  prior_state.rot = body_rotation;
  prior_state.vel = Eigen::Vector3d(7.0, 8.0, 9.0);
  prior_state.ba = Eigen::Vector3d(0.4, 0.5, 0.6);
  filter.change_x(prior_state);
  ImuPointCloud output;
  setOutputSentinel(output);
  const MeasurementGroup group = makeGoldenInitializationGroup();

  const ImuProcessResult result =
      processor.process(group, filter, output);

  requireResult(
      result,
      ImuProcessStatus::kInitializing,
      std::nullopt,
      "first initialization");
  requireOutputSentinel(output, "first initialization changed output");

  const auto snapshot =
      ImuProcessorInitializationTestAccess::snapshot(processor);
  require(
      snapshot.mean_acceleration.isApprox(
          Eigen::Vector3d(2.0, 3.0, -10.0), kTolerance),
      "initial accelerometer mean");
  require(
      snapshot.mean_angular_velocity.isApprox(
          Eigen::Vector3d(2.0, -3.0, 4.0), kTolerance),
      "initial gyroscope mean");
  require(
      snapshot.accelerometer_covariance.isApprox(
          Eigen::Vector3d(0.25, 0.25, 0.25), kTolerance),
      "initial accelerometer covariance");
  require(
      snapshot.gyroscope_covariance.isApprox(
          Eigen::Vector3d(0.25, 0.25, 0.25), kTolerance),
      "initial gyroscope covariance");
  require(
      snapshot.sample_count == 3 &&
          snapshot.needs_initialization &&
          snapshot.last_imu.has_value() &&
          snapshot.last_imu->sample.raw_timestamp_seconds == 10.05 &&
          snapshot.last_imu->sample.specific_force_g ==
              std::array<double, 3>{3.0, 4.0, -11.0} &&
          snapshot.last_imu->sample.angular_velocity_rad_per_second ==
              std::array<double, 3>{3.0, -4.0, 5.0} &&
          snapshot.last_imu->corrected_timestamp_seconds == 10.05 &&
          snapshot.last_lidar_end_time_seconds == 10.1,
      "initial processor bookkeeping");

  const state_ikfom state = filter.get_x();
  requireNear(
      state.grav[0], -1.845506199594941, "initial gravity x");
  requireNear(
      state.grav[1], -2.768259299392412, "initial gravity y");
  requireNear(state.grav[2], 9.227530997974704, "initial gravity z");
  requireNear(state.bg[0], 2.0, "initial gyro bias x");
  requireNear(state.bg[1], -3.0, "initial gyro bias y");
  requireNear(state.bg[2], 4.0, "initial gyro bias z");
  require(
      Eigen::Vector3d(state.pos[0], state.pos[1], state.pos[2])
          .isApprox(Eigen::Vector3d(4.0, 5.0, 6.0), kTolerance),
      "initialization changed position");
  require(
      state.rot.toRotationMatrix().isApprox(
          body_rotation, kTolerance),
      "initialization changed body rotation");
  require(
      Eigen::Vector3d(state.vel[0], state.vel[1], state.vel[2])
          .isApprox(Eigen::Vector3d(7.0, 8.0, 9.0), kTolerance),
      "initialization changed velocity");
  require(
      Eigen::Vector3d(state.ba[0], state.ba[1], state.ba[2])
          .isApprox(Eigen::Vector3d(0.4, 0.5, 0.6), kTolerance),
      "initialization changed accelerometer bias");
  require(
      state.offset_R_L_I.toRotationMatrix().isApprox(
          extrinsic_rotation, kTolerance),
      "initial extrinsic rotation");
  require(
      Eigen::Vector3d(
          state.offset_T_L_I[0],
          state.offset_T_L_I[1],
          state.offset_T_L_I[2])
          .isApprox(Eigen::Vector3d(0.5, -0.25, 1.25), kTolerance),
      "initial extrinsic translation");

  const ImuFilter::cov covariance = filter.get_P();
  for (int row = 0; row < covariance.rows(); ++row) {
    for (int column = 0; column < covariance.cols(); ++column) {
      double expected = row == column ? 1.0 : 0.0;
      if (row == column && row >= 6 && row <= 11) {
        expected = 0.00001;
      } else if (row == column && row >= 15 && row <= 17) {
        expected = 0.0001;
      } else if (row == column && row >= 18 && row <= 20) {
        expected = 0.001;
      } else if (row == column && row >= 21) {
        expected = 0.00001;
      }
      requireNear(
          covariance(row, column),
          expected,
          "initial covariance");
    }
  }
}

// Verifies that the threshold group stays I and only the next group propagates.
void verifyInitializationThreshold() {
  ImuProcessor processor;
  const Eigen::Vector3d configured_accelerometer_covariance(
      0.2, 0.3, 0.4);
  const Eigen::Vector3d configured_gyroscope_covariance(
      0.5, 0.6, 0.7);
  processor.setAccelerometerCovariance(
      configured_accelerometer_covariance);
  processor.setGyroscopeCovariance(configured_gyroscope_covariance);
  ImuFilter filter;
  initializeFilter(filter);
  ImuPointCloud output;
  setOutputSentinel(output);

  for (int index = 1; index <= 10; ++index) {
    const double end_time = 0.01 * index;
    const MeasurementGroup initialization_group = makeGroup(
        end_time - 0.01,
        end_time,
        {makeImu(end_time, {0.0, 0.0, -9.81})});
    const ImuProcessResult result =
        processor.process(initialization_group, filter, output);
    requireResult(
        result,
        ImuProcessStatus::kInitializing,
        std::nullopt,
        "initialization threshold group",
        index == 10);
    requireOutputSentinel(
        output, "initialization threshold group changed output");
    const auto snapshot =
        ImuProcessorInitializationTestAccess::snapshot(processor);
    require(
        snapshot.sample_count == index + 1 &&
            snapshot.needs_initialization == (index < 10) &&
            snapshot.last_imu.has_value() &&
            snapshot.last_imu->sample.raw_timestamp_seconds == end_time &&
            snapshot.last_imu->sample.specific_force_g ==
                std::array<double, 3>{0.0, 0.0, -9.81} &&
            snapshot.last_imu->sample.angular_velocity_rad_per_second ==
                std::array<double, 3>{0.0, 0.0, 0.0} &&
            snapshot.last_imu->corrected_timestamp_seconds == end_time &&
            snapshot.last_lidar_end_time_seconds == end_time,
        "initialization threshold bookkeeping");
    if (index == 10) {
      require(
          snapshot.accelerometer_covariance.isApprox(
              configured_accelerometer_covariance, 0.0) &&
              snapshot.gyroscope_covariance.isApprox(
                  configured_gyroscope_covariance, 0.0),
          "initialization threshold configured covariance activation");
    }
  }

  const MeasurementGroup first_propagation =
      makePropagationSmokeGroup(0.1, 0.11);
  requireResult(
      processor.process(first_propagation, filter, output),
      ImuProcessStatus::kPropagatedToEnd,
      0.11,
      "first post-initialization group");
}

}  // namespace

// Verifies task-4.2 first-I, threshold, result, and no-reset contracts.
void verifyImuProcessorInitialization() {
  using ProcessSignature = ImuProcessResult (ImuProcessor::*)(
      const MeasurementGroup&, ImuFilter&, ImuPointCloud&);
  static_assert(std::is_same_v<
                decltype(static_cast<ProcessSignature>(
                    &ImuProcessor::process)),
                ProcessSignature>);
  static_assert(!HasLowercaseReset<ImuProcessor>::value);
  static_assert(!HasLegacyReset<ImuProcessor>::value);
  static_assert(!HasFirstLidarTimeSetter<ImuProcessor>::value);

  verifyInitializationDefaults();
  verifyFirstInitializationGolden();
  verifyInitializationThreshold();
}
