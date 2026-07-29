#include "ros1_frontend_combination_test_support.hpp"

#include "ros1/imu_message_adapter.hpp"
#include "ros1/mid360_message_adapter.hpp"

#include <livox_ros_driver/CustomMsg.h>
#include <sensor_msgs/Imu.h>

#include <algorithm>
#include <iterator>
#include <limits>
#include <stdexcept>
#include <type_traits>
#include <utility>

namespace fast_lio {
namespace ros1_combination_test {
namespace {

// Converts one positive integer nanosecond timestamp without decimal parsing.
ros::Time makeRosTime(std::int64_t timestamp_nanoseconds) {
  require(timestamp_nanoseconds >= 0, "negative synthetic ROS timestamp");
  const std::int64_t seconds =
      timestamp_nanoseconds / kNanosecondsPerSecond;
  const std::int64_t nanoseconds =
      timestamp_nanoseconds % kNanosecondsPerSecond;
  require(
      seconds <= std::numeric_limits<std::uint32_t>::max(),
      "synthetic ROS timestamp exceeds ROS 1 range");
  return ros::Time(
      static_cast<std::uint32_t>(seconds),
      static_cast<std::uint32_t>(nanoseconds));
}

// Builds an empty, normal, or deliberately oversized valid Livox message.
livox_ros_driver::CustomMsg makeLidarMessage(
    std::int64_t timestamp_nanoseconds,
    std::size_t source_point_count) {
  require(
      source_point_count <= std::numeric_limits<std::uint32_t>::max(),
      "synthetic Livox point count exceeds message range");
  livox_ros_driver::CustomMsg message;
  message.header.stamp = makeRosTime(timestamp_nanoseconds);
  message.points.resize(source_point_count);
  message.point_num = static_cast<std::uint32_t>(source_point_count);
  if (source_point_count == kNormalLidarSourcePoints) {
    livox_ros_driver::CustomPoint& point = message.points[1];
    point.x = 1.0F;
    point.tag = 0;
    point.line = 0;
    point.offset_time = 0;
  } else if (source_point_count >= kMappingLidarSourcePoints) {
    for (std::size_t index = 1; index < source_point_count; ++index) {
      livox_ros_driver::CustomPoint& point = message.points[index];
      const std::size_t plane_index = index - 1;
      point.x = static_cast<float>(
          static_cast<int>(plane_index % 3) - 1);
      point.y = static_cast<float>(
          static_cast<int>((plane_index / 3) % 3) - 1);
      point.z = 1.0F + static_cast<float>(plane_index / 9);
      point.reflectivity = static_cast<std::uint8_t>(plane_index);
      point.tag = 0;
      point.line = 0;
      point.offset_time = 0;
    }
  }
  return message;
}

// Returns the fixed production mapping configuration used by combinations.
core::MappingConfig makeMappingConfig() {
  core::MappingConfig config;
  config.scan_voxel_leaf_size = 0.25;
  return config;
}

// Builds one finite or deliberately non-finite ROS IMU message.
sensor_msgs::Imu makeImuMessage(
    std::int64_t timestamp_nanoseconds,
    const std::array<double, 3>& acceleration) {
  sensor_msgs::Imu message;
  message.header.stamp = makeRosTime(timestamp_nanoseconds);
  message.linear_acceleration.x = acceleration[0];
  message.linear_acceleration.y = acceleration[1];
  message.linear_acceleration.z = acceleration[2];
  message.angular_velocity.x = 0.0;
  message.angular_velocity.y = 0.0;
  message.angular_velocity.z = 0.0;
  return message;
}

// Initializes the test-owned IKFoM process callbacks and fixed thresholds.
void initializeFilter(core::ImuFilter& filter) {
  double limits[state_ikfom::DOF];
  std::fill(std::begin(limits), std::end(limits), 0.001);
  filter.init_dyn_runtime_share(
      get_f, df_dx, df_dw, 4, limits);
}

template <typename T, typename = void>
struct HasResetMethod : std::false_type {};

template <typename T>
struct HasResetMethod<
    T,
    std::void_t<decltype(std::declval<T&>().reset())>>
    : std::true_type {};

template <typename T, typename = void>
struct HasUpperResetMethod : std::false_type {};

template <typename T>
struct HasUpperResetMethod<
    T,
    std::void_t<decltype(std::declval<T&>().Reset())>>
    : std::true_type {};

template <typename T, typename = void>
struct HasResumeMethod : std::false_type {};

template <typename T>
struct HasResumeMethod<
    T,
    std::void_t<decltype(std::declval<T&>().resume())>>
    : std::true_type {};

template <typename T, typename = void>
struct HasRecoverMethod : std::false_type {};

template <typename T>
struct HasRecoverMethod<
    T,
    std::void_t<decltype(std::declval<T&>().recover())>>
    : std::true_type {};

template <typename T, typename = void>
struct HasUpperRecoverMethod : std::false_type {};

template <typename T>
struct HasUpperRecoverMethod<
    T,
    std::void_t<decltype(std::declval<T&>().Recover())>>
    : std::true_type {};

template <typename T, typename = void>
struct HasBoundaryImuField : std::false_type {};

template <typename T>
struct HasBoundaryImuField<
    T,
    std::void_t<decltype(std::declval<T&>().boundary_imu)>>
    : std::true_type {};

template <typename T, typename = void>
struct HasResumeTimeField : std::false_type {};

template <typename T>
struct HasResumeTimeField<
    T,
    std::void_t<decltype(std::declval<T&>().resume_time)>>
    : std::true_type {};

template <typename T, typename = void>
struct HasRecoverEnumerator : std::false_type {};

template <typename T>
struct HasRecoverEnumerator<T, std::void_t<decltype(T::kRecover)>>
    : std::true_type {};

}  // namespace

// Stops the combination test with one precise diagnostic.
void require(bool condition, const std::string& message) {
  if (!condition) {
    throw std::runtime_error(message);
  }
}

// Constructs a fresh frontend, coordinator, processor, EKF, and output.
CombinationFixture::CombinationFixture(
    core::SensorFrontendConfig config)
    : config_(std::move(config)),
      frontend_(config_),
      mapping_engine_(makeMappingConfig()) {
  initializeFilter(filter_);
}

// Adapts and records one valid Livox callback.
core::PushResult CombinationFixture::pushLidar(
    std::int64_t timestamp_nanoseconds,
    std::size_t source_point_count) {
  const livox_ros_driver::CustomMsg message =
      makeLidarMessage(timestamp_nanoseconds, source_point_count);
  core::Mid360Frame frame{};
  require(
      ros1::convertMid360Message(message, frame),
      "valid synthetic Livox message was rejected by adapter");
  core::PushResult result = frontend_.pushLidar(std::move(frame));
  ros1::recordFrontendPushResult(state_, result);
  return result;
}

// Adapts and records one valid IMU callback.
core::PushResult CombinationFixture::pushImu(
    std::int64_t timestamp_nanoseconds,
    const std::array<double, 3>& acceleration) {
  const sensor_msgs::Imu message =
      makeImuMessage(timestamp_nanoseconds, acceleration);
  core::ImuSample sample{};
  require(
      ros1::convertImuMessage(message, sample),
      "valid synthetic IMU message was rejected by adapter");
  core::PushResult result = frontend_.pushImu(sample);
  ros1::recordFrontendPushResult(state_, result);
  return result;
}

// Records an actual IMU-adapter rejection for one non-finite message.
void CombinationFixture::recordNonFiniteImuRejection(
    std::int64_t timestamp_nanoseconds) {
  sensor_msgs::Imu message =
      makeImuMessage(timestamp_nanoseconds, kGravityAcceleration);
  message.linear_acceleration.x =
      std::numeric_limits<double>::quiet_NaN();
  core::ImuSample sample{};
  require(
      !ros1::convertImuMessage(message, sample),
      "non-finite synthetic IMU unexpectedly passed the adapter");
  ros1::recordAdapterRejection(state_);
}

// Reduces all callback observations from the current synthetic spin.
ros1::SpinAction CombinationFixture::finishSpin() {
  return ros1::coordinateAfterSpinOnce(state_);
}

// Fetches one frontend result and records the number of fetch attempts.
core::MeasurementResult CombinationFixture::fetch() {
  ++fetch_count_;
  return frontend_.tryGetMeasurement();
}

// Coordinates one fetched result through the production first-frame seam.
ros1::MeasurementAction CombinationFixture::coordinateMeasurement(
    const core::MeasurementResult& result) {
  return ros1::coordinateMeasurement(state_, result);
}

// Processes one moved group with the real internal IMU processor.
core::ImuProcessResult CombinationFixture::process(
    const core::MeasurementGroup& measurement) {
  return processor_.process(measurement, filter_, output_);
}

// Coordinates one real or deliberately corrupted processor proof.
ros1::ProcessAction CombinationFixture::coordinateProcess(
    const core::MeasurementGroup& measurement,
    const core::ImuProcessResult& result) {
  return ros1::coordinateImuProcessResult(
      state_, measurement, result);
}

// Processes one group through the complete production MappingEngine.
core::MappingResult CombinationFixture::processMapping(
    const core::MeasurementGroup& measurement) {
  const auto snapshot = state_.snapshot();
  require(
      snapshot.first_lidar_time_seconds.has_value(),
      "mapping process has no first-LiDAR time");
  core::MappingOutputRequest output_request;
  output_request.undistorted_world = true;
  output_request.undistorted_imu_body = true;
  return mapping_engine_.process(
      measurement,
      *snapshot.first_lidar_time_seconds,
      output_request);
}

// Coordinates one real or deliberately corrupted mapping-engine result.
ros1::ProcessAction CombinationFixture::coordinateMapping(
    const core::MeasurementGroup& measurement,
    const core::MappingResult& result) {
  return ros1::coordinateMappingResult(
      state_, measurement, result);
}

// Returns the exact production configuration used by this fixture.
const core::SensorFrontendConfig& CombinationFixture::config() const {
  return config_;
}

// Returns a value snapshot of durable production coordinator state.
ros1::EpochCoordinatorSnapshot CombinationFixture::state() const {
  return state_.snapshot();
}

// Returns the caller-owned processor output cloud.
const core::ImuPointCloud& CombinationFixture::output() const {
  return output_;
}

// Returns how many frontend acquisition attempts the scenario performed.
std::size_t CombinationFixture::fetchCount() const {
  return fetch_count_;
}

// Fetches one ready group and applies the production measurement coordinator.
core::MeasurementResult takeReady(
    CombinationFixture& fixture,
    ros1::MeasurementAction expected_action,
    const std::string& label) {
  core::MeasurementResult result = fixture.fetch();
  require(
      result.status == core::MeasurementStatus::kReady &&
          result.measurement.has_value(),
      label + " did not produce one ready group");
  require(
      fixture.coordinateMeasurement(result) == expected_action,
      label + " selected an unexpected measurement action");
  return result;
}

// Runs the real processor and immediately applies production result handling.
CoordinatedProcessResult processReady(
    CombinationFixture& fixture,
    const core::MeasurementGroup& measurement) {
  core::ImuProcessResult result = fixture.process(measurement);
  const ros1::ProcessAction action =
      fixture.coordinateProcess(measurement, result);
  return {std::move(result), action};
}

// Runs MappingEngine and immediately applies production result handling.
CoordinatedMappingResult processMappingReady(
    CombinationFixture& fixture,
    const core::MeasurementGroup& measurement) {
  core::MappingResult result = fixture.processMapping(measurement);
  const ros1::ProcessAction action =
      fixture.coordinateMapping(measurement, result);
  return {std::move(result), action};
}

// Maps the normal fixed-offset test inputs through the production factory.
core::SensorFrontendConfig makeFixedOffsetConfig() {
  return ros1::makeSensorFrontendConfig(
      false, 2, 0.01, 1, false, 0.125);
}

// Maps the self-synchronizing test inputs through the production factory.
core::SensorFrontendConfig makeSelfSyncConfig() {
  return ros1::makeSensorFrontendConfig(
      false, 2, 0.01, 1, true, 0.0);
}

// Pushes one fixed-offset LiDAR/IMU pair without ending the current spin.
void pushFixedOffsetPair(
    CombinationFixture& fixture,
    std::int64_t lidar_timestamp_nanoseconds,
    const std::array<double, 3>& acceleration,
    std::size_t source_point_count) {
  const core::PushResult lidar =
      fixture.pushLidar(lidar_timestamp_nanoseconds, source_point_count);
  const core::PushResult imu = fixture.pushImu(
      lidar_timestamp_nanoseconds + kFixedOffsetNanoseconds,
      acceleration);
  require(
      lidar.status == core::PushStatus::kAccepted &&
          imu.status == core::PushStatus::kAccepted,
      "normal fixed-offset pair was not accepted");
}

// Reaches the real processor once while preserving initialization state.
void startFixedOffsetProcessing(
    CombinationFixture& fixture,
    std::int64_t base_nanoseconds) {
  pushFixedOffsetPair(fixture, base_nanoseconds);
  require(
      fixture.finishSpin() == ros1::SpinAction::kContinue,
      "first fixed-offset spin did not continue");
  (void)takeReady(
      fixture,
      ros1::MeasurementAction::kSkipFirst,
      "first fixed-offset frame");

  pushFixedOffsetPair(
      fixture, base_nanoseconds + kFrameStepNanoseconds);
  require(
      fixture.finishSpin() == ros1::SpinAction::kContinue,
      "second fixed-offset spin did not continue");
  core::MeasurementResult second = takeReady(
      fixture,
      ros1::MeasurementAction::kProcess,
      "second fixed-offset frame");
  const CoordinatedProcessResult processed =
      processReady(fixture, *second.measurement);
  require(
      processed.result.status == core::ImuProcessStatus::kInitializing &&
          processed.action == ros1::ProcessAction::kInitializingContinue,
      "real processor did not enter deterministic initialization");
}

// Proves at compile time that no production C/recovery surface exists.
void verifyNoProductionRecoverySurface() {
  static_assert(!HasResetMethod<core::SensorFrontend>::value);
  static_assert(!HasUpperResetMethod<core::SensorFrontend>::value);
  static_assert(!HasResumeMethod<core::SensorFrontend>::value);
  static_assert(!HasRecoverMethod<core::SensorFrontend>::value);
  static_assert(!HasUpperRecoverMethod<core::SensorFrontend>::value);
  static_assert(!HasResetMethod<core::ImuProcessor>::value);
  static_assert(!HasUpperResetMethod<core::ImuProcessor>::value);
  static_assert(!HasResumeMethod<core::ImuProcessor>::value);
  static_assert(!HasRecoverMethod<core::ImuProcessor>::value);
  static_assert(!HasUpperRecoverMethod<core::ImuProcessor>::value);
  static_assert(!HasBoundaryImuField<core::PushResult>::value);
  static_assert(!HasBoundaryImuField<core::MeasurementResult>::value);
  static_assert(!HasBoundaryImuField<core::ImuProcessResult>::value);
  static_assert(!HasResumeTimeField<core::PushResult>::value);
  static_assert(!HasResumeTimeField<core::MeasurementResult>::value);
  static_assert(!HasResumeTimeField<core::ImuProcessResult>::value);
  static_assert(!HasRecoverEnumerator<ros1::SpinAction>::value);
  static_assert(!HasRecoverEnumerator<ros1::MeasurementAction>::value);
  static_assert(!HasRecoverEnumerator<ros1::ProcessAction>::value);
}

}  // namespace ros1_combination_test
}  // namespace fast_lio
