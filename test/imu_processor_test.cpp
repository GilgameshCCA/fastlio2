#include "fast_lio/core/measurement_group.hpp"
#include "imu_processor_capacity_test.hpp"
#include "imu_processor_fixture_test.hpp"
#include "imu_processor_initialization_test.hpp"
#include "imu_processor_propagation_test.hpp"
#include "imu_processor.hpp"
#include "use-ikfom.hpp"

#include <omp.h>

#include <array>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>

// Returns the process-noise trace from the second IKFoM translation unit.
double useIkfomOdrProbe();

namespace {
using fast_lio::core::GroupedImuSample;
using fast_lio::core::ImuPoint;
using fast_lio::core::ImuPointCloud;
using fast_lio::core::ImuPose;
using fast_lio::core::ImuProcessor;
using fast_lio::core::MeasurementGroup;

// Stops the dependency-contract test with a precise diagnostic.
void require(bool condition, const std::string& message) {
  if (!condition) {
    throw std::runtime_error(message);
  }
}

// Verifies every fixed file before direct IMU fixture replay.
void verifyFixtureHashes() {
  const std::string command =
      std::string(FAST_LIO_SHA256SUM_EXECUTABLE) +
      " --check SHA256SUMS";
  require(
      std::system(command.c_str()) == 0,
      "IMU processor fixture SHA-256 check failed");
}

// Verifies the move-only input boundary reserved for the IMU processor.
void verifyMeasurementInputContract() {
  static_assert(std::is_move_constructible_v<MeasurementGroup>);
  static_assert(!std::is_copy_constructible_v<MeasurementGroup>);

  const GroupedImuSample imu{
      {1.0, {0.0, 0.0, 9.81}, {0.0, 0.0, 0.0}},
      1.1};
  MeasurementGroup group{
      7,
      1.0,
      1.1,
      std::make_unique<pcl::PointCloud<pcl::PointXYZINormal>>(),
      {imu}};
  require(group.lidar != nullptr, "measurement cloud ownership was lost");
  require(group.imu_samples.size() == 1, "IMU value ownership was lost");
  require(
      group.imu_samples.front().sample.raw_timestamp_seconds == 1.0,
      "raw IMU timestamp changed");
  require(
      group.imu_samples.front().corrected_timestamp_seconds == 1.1,
      "corrected IMU timestamp changed");
}

// Verifies the task-4.1 point, pose, and processor ownership boundaries.
void verifyProcessorTypeBoundary() {
  static_assert(std::is_same_v<
                MeasurementGroup::Point, pcl::PointXYZINormal>);
  static_assert(std::is_same_v<
                MeasurementGroup::PointCloud,
                pcl::PointCloud<pcl::PointXYZINormal>>);
  static_assert(std::is_same_v<ImuPoint, MeasurementGroup::Point>);
  static_assert(std::is_same_v<
                ImuPointCloud, MeasurementGroup::PointCloud>);
  static_assert(!std::is_copy_constructible_v<ImuProcessor>);
  static_assert(!std::is_copy_assignable_v<ImuProcessor>);

  ImuProcessor processor;
  (void)processor;

  const Eigen::Vector3d acceleration(1.0, 2.0, 3.0);
  const Eigen::Vector3d angular_velocity(4.0, 5.0, 6.0);
  const Eigen::Vector3d velocity(7.0, 8.0, 9.0);
  const Eigen::Vector3d position(10.0, 11.0, 12.0);
  Eigen::Matrix3d rotation;
  rotation <<
      13.0, 14.0, 15.0,
      16.0, 17.0, 18.0,
      19.0, 20.0, 21.0;
  const ImuPose pose = fast_lio::core::makeImuPose(
      0.25, acceleration, angular_velocity, velocity, position, rotation);

  require(pose.offset_time_seconds == 0.25, "pose time changed");
  require(
      pose.acceleration == std::array<double, 3>{1.0, 2.0, 3.0},
      "pose acceleration indexing changed");
  require(
      pose.angular_velocity == std::array<double, 3>{4.0, 5.0, 6.0},
      "pose angular-velocity indexing changed");
  require(
      pose.velocity == std::array<double, 3>{7.0, 8.0, 9.0},
      "pose velocity indexing changed");
  require(
      pose.position == std::array<double, 3>{10.0, 11.0, 12.0},
      "pose position indexing changed");
  require(
      pose.rotation_row_major ==
          std::array<double, 9>{
              13.0, 14.0, 15.0,
              16.0, 17.0, 18.0,
              19.0, 20.0, 21.0},
      "pose rotation indexing changed");
}

// Verifies IKFoM values and OpenMP across multiple core translation units.
void verifyIkfomOpenMpClosure() {
  const auto covariance = process_noise_cov();
  require(
      covariance.rows() == 12 && covariance.cols() == 12,
      "IKFoM process-noise covariance shape changed");
  require(
      std::isfinite(covariance.trace()) && covariance.trace() > 0.0,
      "IKFoM process-noise covariance is invalid");
  for (int row = 0; row < covariance.rows(); ++row) {
    for (int column = 0; column < covariance.cols(); ++column) {
      const double expected =
          row != column ? 0.0 : (row < 6 ? 0.0001 : 0.00001);
      require(
          covariance(row, column) == expected,
          "IKFoM process-noise covariance values changed");
    }
  }
  require(
      useIkfomOdrProbe() == covariance.trace(),
      "IKFoM helpers differ between translation units");
  require(omp_get_max_threads() > 0, "OpenMP runtime is unavailable");
}

}  // namespace

// Runs the task-4.1 IMU type, translation-unit, and dependency contract.
int main() {
  try {
    verifyMeasurementInputContract();
    verifyProcessorTypeBoundary();
    verifyIkfomOpenMpClosure();
    verifyImuProcessorInitialization();
    verifyImuProcessorInitializationFaults();
    verifyImuProcessorConfigurationFaults();
    verifyImuProcessorPropagationBoundaries();
    verifyImuProcessorCapacityStability();
    verifyFixtureHashes();
    verifyImuProcessorFixtureEquivalence();
    std::cout << "IMU processor task-4.4 contract passed\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "IMU processor build contract failed: "
              << error.what() << '\n';
    return 1;
  }
}
