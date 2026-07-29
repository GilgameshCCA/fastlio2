#include "imu_processor_initialization_test.hpp"

#include "imu_processor_test_support.hpp"

#include <cmath>
#include <limits>
#include <optional>
#include <string>

namespace {

using fast_lio::core::ImuFilter;
using fast_lio::core::ImuPointCloud;
using fast_lio::core::ImuProcessor;
using fast_lio::core::ImuProcessStatus;
using fast_lio::test_support::initializeDistinctFilter;
using fast_lio::test_support::makeGoldenInitializationGroup;
using fast_lio::test_support::require;
using fast_lio::test_support::requireFiltersEqual;
using fast_lio::test_support::requireOutputSentinel;
using fast_lio::test_support::requireProcessorSnapshotsEqual;
using fast_lio::test_support::requireResult;
using fast_lio::test_support::setOutputSentinel;
using fast_lio::test_support::snapshotProcessor;

using ProcessorMutation = void (*)(ImuProcessor&);

// Applies one invalid configuration and proves failure is fully atomic.
void requireConfigurationFaultIsAtomic(
    ProcessorMutation invalidate,
    ProcessorMutation restore,
    const std::string& message) {
  ImuProcessor processor;
  processor.setFirstLidarTime(0.75);
  invalidate(processor);
  const auto processor_before = snapshotProcessor(processor);
  ImuFilter filter;
  ImuFilter untouched_filter;
  initializeDistinctFilter(filter);
  initializeDistinctFilter(untouched_filter);
  ImuPointCloud output;
  setOutputSentinel(output);

  requireResult(
      processor.process(
          makeGoldenInitializationGroup(), filter, output),
      ImuProcessStatus::kFault,
      std::nullopt,
      message);
  requireFiltersEqual(filter, untouched_filter, message + " changed EKF");
  requireProcessorSnapshotsEqual(
      snapshotProcessor(processor),
      processor_before,
      message + " changed processor");
  requireOutputSentinel(output, message + " changed output");

  restore(processor);
  ImuProcessor reference_processor;
  reference_processor.setFirstLidarTime(0.75);
  ImuFilter reference_filter;
  initializeDistinctFilter(reference_filter);
  ImuPointCloud reference_output;
  setOutputSentinel(reference_output);
  requireResult(
      processor.process(
          makeGoldenInitializationGroup(), filter, output),
      ImuProcessStatus::kInitializing,
      std::nullopt,
      message + " recovery");
  requireResult(
      reference_processor.process(
          makeGoldenInitializationGroup(),
          reference_filter,
          reference_output),
      ImuProcessStatus::kInitializing,
      std::nullopt,
      message + " reference");
  requireFiltersEqual(
      filter, reference_filter, message + " changed next initialization");
}

// Verifies negative and non-finite covariance configuration branches.
void verifyConfigurationFaults() {
  requireConfigurationFaultIsAtomic(
      [](ImuProcessor& processor) {
        processor.setAccelerometerCovariance(
            Eigen::Vector3d(-0.1, 0.1, 0.1));
      },
      [](ImuProcessor& processor) {
        processor.setAccelerometerCovariance(
            Eigen::Vector3d(0.1, 0.1, 0.1));
      },
      "negative covariance");
  requireConfigurationFaultIsAtomic(
      [](ImuProcessor& processor) {
        processor.setGyroscopeBiasCovariance(Eigen::Vector3d(
            0.0001,
            std::numeric_limits<double>::quiet_NaN(),
            0.0001));
      },
      [](ImuProcessor& processor) {
        processor.setGyroscopeBiasCovariance(
            Eigen::Vector3d(0.0001, 0.0001, 0.0001));
      },
      "non-finite covariance");
  requireConfigurationFaultIsAtomic(
      [](ImuProcessor& processor) {
        processor.setGyroscopeCovariance(Eigen::Vector3d(
            0.1,
            std::numeric_limits<double>::infinity(),
            0.1));
      },
      [](ImuProcessor& processor) {
        processor.setGyroscopeCovariance(
            Eigen::Vector3d(0.1, 0.1, 0.1));
      },
      "non-finite gyroscope covariance");
  requireConfigurationFaultIsAtomic(
      [](ImuProcessor& processor) {
        processor.setAccelerometerBiasCovariance(Eigen::Vector3d(
            0.0001,
            0.0001,
            std::numeric_limits<double>::quiet_NaN()));
      },
      [](ImuProcessor& processor) {
        processor.setAccelerometerBiasCovariance(
            Eigen::Vector3d(0.0001, 0.0001, 0.0001));
      },
      "non-finite accelerometer-bias covariance");
  requireConfigurationFaultIsAtomic(
      [](ImuProcessor& processor) {
        processor.setExtrinsic(Eigen::Vector3d(
            std::numeric_limits<double>::quiet_NaN(),
            0.0,
            0.0));
      },
      [](ImuProcessor& processor) {
        processor.setExtrinsic(Eigen::Vector3d(0.0, 0.0, 0.0));
      },
      "non-finite extrinsic translation");
  requireConfigurationFaultIsAtomic(
      [](ImuProcessor& processor) {
        Eigen::Matrix3d rotation = Eigen::Matrix3d::Identity();
        rotation(1, 2) = std::numeric_limits<double>::infinity();
        processor.setExtrinsic(Eigen::Vector3d::Zero(), rotation);
      },
      [](ImuProcessor& processor) {
        processor.setExtrinsic(
            Eigen::Vector3d::Zero(), Eigen::Matrix3d::Identity());
      },
      "non-finite extrinsic rotation");
  requireConfigurationFaultIsAtomic(
      [](ImuProcessor& processor) {
        processor.setFirstLidarTime(
            std::numeric_limits<double>::quiet_NaN());
      },
      [](ImuProcessor& processor) {
        processor.setFirstLidarTime(0.75);
      },
      "non-finite first LiDAR time");
}

// Verifies one non-finite caller state leaves all other values untouched.
void verifyNonFiniteStateFault() {
  ImuProcessor processor;
  ImuFilter filter;
  ImuFilter expected_filter;
  initializeDistinctFilter(filter);
  initializeDistinctFilter(expected_filter);
  state_ikfom invalid_state = filter.get_x();
  invalid_state.pos[0] = std::numeric_limits<double>::quiet_NaN();
  filter.change_x(invalid_state);
  const ImuFilter::cov covariance_before = filter.get_P();
  const auto processor_before = snapshotProcessor(processor);
  ImuPointCloud output;
  setOutputSentinel(output);

  requireResult(
      processor.process(
          makeGoldenInitializationGroup(), filter, output),
      ImuProcessStatus::kFault,
      std::nullopt,
      "non-finite EKF state");
  require(
      std::isnan(filter.get_x().pos[0]) &&
          filter.get_P().isApprox(covariance_before, 0.0),
      "non-finite EKF state was modified");
  state_ikfom restored_state = filter.get_x();
  restored_state.pos[0] = expected_filter.get_x().pos[0];
  filter.change_x(restored_state);
  requireFiltersEqual(
      filter, expected_filter, "non-finite EKF state changed other fields");
  requireProcessorSnapshotsEqual(
      snapshotProcessor(processor),
      processor_before,
      "non-finite EKF state changed processor");
  requireOutputSentinel(output, "non-finite EKF state changed output");
}

// Verifies one non-finite caller covariance leaves state and output untouched.
void verifyNonFiniteFilterCovarianceFault() {
  ImuProcessor processor;
  ImuFilter filter;
  ImuFilter expected_filter;
  initializeDistinctFilter(filter);
  initializeDistinctFilter(expected_filter);
  ImuFilter::cov baseline_covariance = filter.get_P();
  ImuFilter::cov invalid_covariance = filter.get_P();
  invalid_covariance(4, 7) =
      std::numeric_limits<double>::infinity();
  filter.change_P(invalid_covariance);
  const auto processor_before = snapshotProcessor(processor);
  ImuPointCloud output;
  setOutputSentinel(output);

  requireResult(
      processor.process(
          makeGoldenInitializationGroup(), filter, output),
      ImuProcessStatus::kFault,
      std::nullopt,
      "non-finite EKF covariance");
  const ImuFilter::cov covariance_after = filter.get_P();
  for (int row = 0; row < covariance_after.rows(); ++row) {
    for (int column = 0; column < covariance_after.cols(); ++column) {
      if (row == 4 && column == 7) {
        require(
            std::isinf(covariance_after(row, column)),
            "non-finite EKF covariance entry changed");
      } else {
        require(
            covariance_after(row, column) ==
                baseline_covariance(row, column),
            "finite EKF covariance entry changed");
      }
    }
  }
  filter.change_P(baseline_covariance);
  requireFiltersEqual(
      filter, expected_filter, "non-finite EKF covariance changed state");
  requireProcessorSnapshotsEqual(
      snapshotProcessor(processor),
      processor_before,
      "non-finite EKF covariance changed processor");
  requireOutputSentinel(output, "non-finite EKF covariance changed output");
}

}  // namespace

// Verifies configuration and caller-EKF preflight fault atomicity.
void verifyImuProcessorConfigurationFaults() {
  verifyConfigurationFaults();
  verifyNonFiniteStateFault();
  verifyNonFiniteFilterCovarianceFault();
}
