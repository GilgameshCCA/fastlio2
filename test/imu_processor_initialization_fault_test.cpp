#include "imu_processor_initialization_test.hpp"

#include "imu_processor_test_support.hpp"

#include <cmath>
#include <limits>
#include <optional>
#include <string>

namespace {

using fast_lio::core::ImuFilter;
using fast_lio::core::ImuPointCloud;
using fast_lio::core::ImuProcessStatus;
using fast_lio::core::ImuProcessor;
using fast_lio::core::MeasurementGroup;
using fast_lio::test_support::initializeDistinctFilter;
using fast_lio::test_support::makeGoldenInitializationGroup;
using fast_lio::test_support::makeGroup;
using fast_lio::test_support::makeImu;
using fast_lio::test_support::require;
using fast_lio::test_support::requireFiltersEqual;
using fast_lio::test_support::requireOutputSentinel;
using fast_lio::test_support::requireProcessorSnapshotsEqual;
using fast_lio::test_support::requireResult;
using fast_lio::test_support::setOutputSentinel;
using fast_lio::test_support::snapshotProcessor;

// Verifies one candidate fault and the next valid first-I behavior.
void requireFaultIsAtomic(
    const MeasurementGroup& faulty_group,
    const std::string& message) {
  ImuProcessor processor;
  processor.setFirstLidarTime(0.75);
  ImuFilter filter;
  initializeDistinctFilter(filter);
  ImuFilter untouched_filter;
  initializeDistinctFilter(untouched_filter);
  ImuPointCloud output;
  setOutputSentinel(output);
  const auto processor_before = snapshotProcessor(processor);

  requireResult(
      processor.process(faulty_group, filter, output),
      ImuProcessStatus::kFault,
      std::nullopt,
      message);
  requireFiltersEqual(filter, untouched_filter, message + " changed EKF");
  requireProcessorSnapshotsEqual(
      snapshotProcessor(processor),
      processor_before,
      message + " changed processor");
  requireOutputSentinel(output, message + " changed output");

  ImuProcessor reference_processor;
  reference_processor.setFirstLidarTime(0.75);
  ImuFilter reference_filter;
  initializeDistinctFilter(reference_filter);
  ImuPointCloud reference_output;
  setOutputSentinel(reference_output);
  const MeasurementGroup valid_group = makeGoldenInitializationGroup();
  const MeasurementGroup reference_group =
      makeGoldenInitializationGroup();
  requireResult(
      processor.process(valid_group, filter, output),
      ImuProcessStatus::kInitializing,
      std::nullopt,
      message + " changed processor state");
  requireResult(
      reference_processor.process(
          reference_group, reference_filter, reference_output),
      ImuProcessStatus::kInitializing,
      std::nullopt,
      message + " reference");
  requireFiltersEqual(
      filter, reference_filter, message + " changed next initialization");
}

// Verifies a fault between successful I groups preserves accumulated state.
void verifyMidInitializationFaultAtomicity() {
  ImuProcessor processor;
  ImuProcessor reference_processor;
  ImuFilter filter;
  ImuFilter reference_filter;
  initializeDistinctFilter(filter);
  initializeDistinctFilter(reference_filter);
  ImuPointCloud output;
  ImuPointCloud reference_output;
  setOutputSentinel(output);
  setOutputSentinel(reference_output);

  const MeasurementGroup first_group = makeGroup(
      0.0, 0.1, {makeImu(0.05, {1.0, 0.0, 0.0})});
  const MeasurementGroup reference_first_group = makeGroup(
      0.0, 0.1, {makeImu(0.05, {1.0, 0.0, 0.0})});
  requireResult(
      processor.process(first_group, filter, output),
      ImuProcessStatus::kInitializing,
      std::nullopt,
      "first accumulated initialization");
  requireResult(
      reference_processor.process(
          reference_first_group, reference_filter, reference_output),
      ImuProcessStatus::kInitializing,
      std::nullopt,
      "reference accumulated initialization");
  const auto processor_before_fault = snapshotProcessor(processor);
  const auto reference_before_fault =
      snapshotProcessor(reference_processor);
  requireProcessorSnapshotsEqual(
      processor_before_fault,
      reference_before_fault,
      "pre-fault accumulated processor state");

  const MeasurementGroup zero_mean_group = makeGroup(
      0.1, 0.2, {makeImu(0.15, {-1.0, 0.0, 0.0})});
  requireResult(
      processor.process(zero_mean_group, filter, output),
      ImuProcessStatus::kFault,
      std::nullopt,
      "mid-initialization zero mean");
  requireFiltersEqual(
      filter,
      reference_filter,
      "mid-initialization fault changed EKF");
  requireProcessorSnapshotsEqual(
      snapshotProcessor(processor),
      processor_before_fault,
      "mid-initialization fault changed processor");
  requireOutputSentinel(
      output, "mid-initialization fault changed output");

  const MeasurementGroup next_group = makeGroup(
      0.1, 0.2, {makeImu(0.15, {3.0, 0.0, 0.0})});
  const MeasurementGroup reference_next_group = makeGroup(
      0.1, 0.2, {makeImu(0.15, {3.0, 0.0, 0.0})});
  requireResult(
      processor.process(next_group, filter, output),
      ImuProcessStatus::kInitializing,
      std::nullopt,
      "post-fault accumulated initialization");
  requireResult(
      reference_processor.process(
          reference_next_group, reference_filter, reference_output),
      ImuProcessStatus::kInitializing,
      std::nullopt,
      "reference post-fault initialization");
  requireFiltersEqual(
      filter,
      reference_filter,
      "mid-initialization fault changed accumulated state");
}

// Verifies the required empty, invalid, non-finite, and zero-mean faults.
void verifyInputFaultAtomicity() {
  requireFaultIsAtomic(makeGroup(1.0, 1.1, {}), "empty IMU");
  requireFaultIsAtomic(
      makeGroup(
          1.0,
          1.1,
          {makeImu(1.05, {0.0, 0.0, -9.81})},
          false),
      "null LiDAR");
  requireFaultIsAtomic(
      makeGroup(
          1.1,
          1.0,
          {makeImu(1.05, {0.0, 0.0, -9.81})}),
      "invalid LiDAR interval");
  requireFaultIsAtomic(
      makeGroup(
          std::numeric_limits<double>::quiet_NaN(),
          1.1,
          {makeImu(1.05, {0.0, 0.0, -9.81})}),
      "non-finite LiDAR time");
  requireFaultIsAtomic(
      makeGroup(
          1.0,
          1.1,
          {makeImu(
              1.05,
              {std::numeric_limits<double>::quiet_NaN(),
               0.0,
               -9.81})}),
      "non-finite IMU");

  auto non_finite_raw = makeImu(1.05, {0.0, 0.0, -9.81});
  non_finite_raw.sample.raw_timestamp_seconds =
      std::numeric_limits<double>::quiet_NaN();
  requireFaultIsAtomic(
      makeGroup(1.0, 1.1, {non_finite_raw}),
      "non-finite raw IMU time");
  auto non_finite_corrected = makeImu(1.05, {0.0, 0.0, -9.81});
  non_finite_corrected.corrected_timestamp_seconds =
      std::numeric_limits<double>::infinity();
  requireFaultIsAtomic(
      makeGroup(1.0, 1.1, {non_finite_corrected}),
      "non-finite corrected IMU time");
  requireFaultIsAtomic(
      makeGroup(
          1.0,
          1.1,
          {makeImu(
              1.05,
              {0.0, 0.0, -9.81},
              {0.0,
               std::numeric_limits<double>::infinity(),
               0.0})}),
      "non-finite angular velocity");
  requireFaultIsAtomic(
      makeGroup(
          1.0,
          1.1,
          {
              makeImu(1.01, {1.0, 0.0, 0.0}),
              makeImu(1.02, {-1.0, 0.0, 0.0}),
          }),
      "zero mean acceleration");
  const double maximum = std::numeric_limits<double>::max();
  requireFaultIsAtomic(
      makeGroup(
          1.0,
          1.1,
          {makeImu(1.05, {maximum, maximum, maximum})}),
      "non-finite derived acceleration norm");
}

}  // namespace

// Verifies task-4.2 input and candidate-statistic fault atomicity.
void verifyImuProcessorInitializationFaults() {
  verifyInputFaultAtomicity();
  verifyMidInitializationFaultAtomicity();
}
