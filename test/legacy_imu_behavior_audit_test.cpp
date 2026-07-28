#include "../src/IMU_Processing.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

/**
 * Task 1.2 audit executable for the real legacy ImuProcess.
 *
 * Public interface: run without arguments; exit zero means every documented
 * observation and finite normal path matched. The executable is also run
 * under Memcheck by run_legacy_imu_audit.sh.
 *
 * Boundaries: unsafe observations describe why D2-6 needs an explicit fault;
 * they are not numeric compatibility oracles. This test-only translation unit
 * must not be installed, linked by production code, or reused as a processor.
 */
namespace {

using Filter = esekfom::esekf<state_ikfom, 12, input_ikfom>;

// Stops the audit when a legacy observation differs from its documented path.
void require(bool condition, const std::string& message) {
  if (!condition) {
    throw std::runtime_error(message);
  }
}

// Compares finite scalar observations with a strict audit tolerance.
void requireNear(
    double actual,
    double expected,
    const std::string& message) {
  if (!std::isfinite(actual) || !std::isfinite(expected) ||
      std::abs(actual - expected) > 1e-12) {
    throw std::runtime_error(message);
  }
}

// Initializes the IKFoM propagation callbacks without a measurement model.
void initializeFilter(Filter& filter) {
  double limits[23];
  std::fill(std::begin(limits), std::end(limits), 0.001);
  filter.init_dyn_runtime_share(
      get_f, df_dx, df_dw, 4, limits);
}

// Applies the production node's required IMU configuration call sequence.
void configureProcessor(ImuProcess& processor) {
  processor.set_extrinsic(Zero3d, Eye3d);
  processor.set_gyr_cov(V3D(0.2, 0.2, 0.2));
  processor.set_acc_cov(V3D(0.3, 0.3, 0.3));
  processor.set_gyr_bias_cov(V3D(0.0001, 0.0001, 0.0001));
  processor.set_acc_bias_cov(V3D(0.0001, 0.0001, 0.0001));
}

// Creates one immutable ROS IMU sample for the legacy processor.
sensor_msgs::Imu::ConstPtr makeImu(
    double time_seconds,
    const V3D& acceleration,
    const V3D& angular_velocity = Zero3d) {
  sensor_msgs::Imu::Ptr imu(new sensor_msgs::Imu());
  imu->header.stamp.fromSec(time_seconds);
  imu->linear_acceleration.x = acceleration.x();
  imu->linear_acceleration.y = acceleration.y();
  imu->linear_acceleration.z = acceleration.z();
  imu->angular_velocity.x = angular_velocity.x();
  imu->angular_velocity.y = angular_velocity.y();
  imu->angular_velocity.z = angular_velocity.z();
  return imu;
}

// Creates a fully timed legacy measurement group with optional point data.
MeasureGroup makeGroup(
    double lidar_begin_time,
    double lidar_end_time,
    const std::vector<sensor_msgs::Imu::ConstPtr>& imu_samples,
    bool include_point = false) {
  MeasureGroup group;
  group.lidar_beg_time = lidar_begin_time;
  group.lidar_end_time = lidar_end_time;
  group.imu.assign(imu_samples.begin(), imu_samples.end());
  if (include_point) {
    PointType point{};
    point.x = 1.0f;
    point.y = 2.0f;
    point.z = 3.0f;
    point.curvature = 20.0f;
    group.lidar->push_back(point);
  }
  group.lidar->width =
      static_cast<std::uint32_t>(group.lidar->size());
  group.lidar->height = 1;
  group.lidar->is_dense = true;
  return group;
}

// Reports whether every state and covariance component is finite.
bool filterIsFinite(const Filter& filter) {
  const state_ikfom state = filter.get_x();
  const M3D rotation = state.rot.toRotationMatrix();
  const M3D extrinsic_rotation =
      state.offset_R_L_I.toRotationMatrix();
  for (int index = 0; index < 3; ++index) {
    if (!std::isfinite(state.pos[index]) ||
        !std::isfinite(state.vel[index]) ||
        !std::isfinite(state.bg[index]) ||
        !std::isfinite(state.ba[index]) ||
        !std::isfinite(state.grav[index]) ||
        !std::isfinite(state.offset_T_L_I[index])) {
      return false;
    }
  }
  return rotation.allFinite() && extrinsic_rotation.allFinite() &&
      filter.get_P().allFinite();
}

// Runs the ten one-sample groups that complete legacy IMU initialization.
void completeInitialization(ImuProcess& processor, Filter& filter) {
  PointCloudXYZI::Ptr output(new PointCloudXYZI());
  for (int index = 0; index < 10; ++index) {
    const double begin_time = 0.1 * index;
    const double end_time = begin_time + 0.08;
    const MeasureGroup group = makeGroup(
        begin_time,
        end_time,
        {makeImu(end_time, V3D(0.0, 0.0, -9.81))});
    processor.Process(group, filter, output);
  }
}

// Locks the empty-IMU legacy no-op and stale-output observation.
void testEmptyGroupObservation() {
  ImuProcess processor;
  Filter filter;
  initializeFilter(filter);
  PointCloudXYZI::Ptr output(new PointCloudXYZI());
  PointType sentinel{};
  sentinel.x = 42.0f;
  output->push_back(sentinel);
  const Filter::cov covariance_before = filter.get_P();

  const MeasureGroup empty_group = makeGroup(1.0, 1.1, {});
  processor.Process(empty_group, filter, output);

  require(output->size() == 1, "empty group changed output size");
  requireNear(output->front().x, 42.0, "empty group changed stale output");
  require(
      filter.get_P().isApprox(covariance_before, 0.0),
      "empty group changed covariance");
}

// Confirms one sample is valid during initialization and config dominates.
void testSingleSampleInitializationAndCovariance() {
  ImuProcess processor;
  configureProcessor(processor);
  Filter filter;
  initializeFilter(filter);
  completeInitialization(processor, filter);

  require(filterIsFinite(filter), "single-sample initialization is non-finite");
  for (int index = 0; index < 3; ++index) {
    requireNear(processor.cov_gyr[index], 0.2, "gyro covariance scale");
    requireNear(processor.cov_acc[index], 0.3, "acc covariance scale");
  }
}

// Confirms MTK value-initializes input_ikfom rather than leaving it undefined.
void testDefaultInputIsZero() {
  const input_ikfom input;
  for (int index = 0; index < 3; ++index) {
    requireNear(input.acc[index], 0.0, "default input acceleration");
    requireNear(input.gyro[index], 0.0, "default input angular velocity");
  }
}

// Exercises the first post-initialization propagation under Memcheck.
void testFirstUndistortionReadDominance() {
  ImuProcess processor;
  configureProcessor(processor);
  Filter filter;
  initializeFilter(filter);
  completeInitialization(processor, filter);

  PointCloudXYZI::Ptr output(new PointCloudXYZI());
  const MeasureGroup group = makeGroup(
      1.0,
      1.08,
      {makeImu(
          1.02,
          V3D(0.1, 0.2, -9.7),
          V3D(0.01, -0.02, 0.03))},
      true);
  processor.Process(group, filter, output);

  require(filterIsFinite(filter), "first propagation is non-finite");
  require(output->size() == 1, "first propagation lost the point");
  require(
      std::isfinite(output->front().x) &&
          std::isfinite(output->front().y) &&
          std::isfinite(output->front().z),
      "first propagation produced a non-finite point");
}

// Records the legacy zero-input prediction when every interval is skipped.
void testAllIntervalsSkippedObservation() {
  ImuProcess processor;
  configureProcessor(processor);
  Filter filter;
  initializeFilter(filter);
  completeInitialization(processor, filter);

  PointCloudXYZI::Ptr output(new PointCloudXYZI());
  const state_ikfom before = filter.get_x();
  const MeasureGroup skipped_group = makeGroup(
      1.0,
      1.08,
      {makeImu(0.97, V3D(0.0, 0.0, -9.81))},
      true);
  processor.Process(skipped_group, filter, output);
  const state_ikfom after = filter.get_x();

  const V3D velocity_delta(
      after.vel[0] - before.vel[0],
      after.vel[1] - before.vel[1],
      after.vel[2] - before.vel[2]);
  require(
      velocity_delta.norm() > 1e-6,
      "all-skipped path did not perform its zero-input prediction");
  require(filterIsFinite(filter), "all-skipped path is non-finite");
  require(output->size() == 1, "all-skipped path lost the point");
}

// Records that a zero initialization mean contaminates the legacy EKF.
void testZeroMeanAccelerationObservation() {
  ImuProcess processor;
  configureProcessor(processor);
  Filter filter;
  initializeFilter(filter);
  PointCloudXYZI::Ptr output(new PointCloudXYZI());
  const MeasureGroup group = makeGroup(
      0.0,
      0.1,
      {
          makeImu(0.01, V3D(1.0, 0.0, 0.0)),
          makeImu(0.02, V3D(-1.0, 0.0, 0.0)),
      });
  processor.Process(group, filter, output);
  require(
      !filterIsFinite(filter),
      "zero acceleration mean unexpectedly remained finite");
}

// Records that non-finite IMU input contaminates the legacy EKF.
void testNonFiniteInputObservation() {
  ImuProcess processor;
  configureProcessor(processor);
  Filter filter;
  initializeFilter(filter);
  PointCloudXYZI::Ptr output(new PointCloudXYZI());
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const MeasureGroup group = makeGroup(
      0.0,
      0.1,
      {makeImu(0.01, V3D(nan, 0.0, -9.81))});
  processor.Process(group, filter, output);
  require(
      !filterIsFinite(filter),
      "non-finite IMU unexpectedly remained finite");
}

}  // namespace

// Runs the task 1.2 legacy IMU runtime and Memcheck audit cases.
int main() {
  try {
    testEmptyGroupObservation();
    testSingleSampleInitializationAndCovariance();
    testDefaultInputIsZero();
    testFirstUndistortionReadDominance();
    testAllIntervalsSkippedObservation();
    testZeroMeanAccelerationObservation();
    testNonFiniteInputObservation();
  } catch (const std::exception& error) {
    std::cerr << "[FAIL] legacy IMU audit: " << error.what() << '\n';
    return 1;
  }
  std::cout << "[PASS] legacy IMU behavior audit\n";
  return 0;
}
