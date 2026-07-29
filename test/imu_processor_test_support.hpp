#ifndef FAST_LIO_TEST_IMU_PROCESSOR_TEST_SUPPORT_HPP
#define FAST_LIO_TEST_IMU_PROCESSOR_TEST_SUPPORT_HPP

#include "imu_processor_initialization_test_access.hpp"
#include "imu_processor_storage_test_access.hpp"

#include <array>
#include <optional>
#include <string>
#include <vector>

namespace fast_lio {
namespace test_support {

/**
 * Shared value helpers for internal IMU processor tests.
 *
 * The functions build real MeasurementGroup and IKFoM objects, compare every
 * caller-visible state field, and preserve one recognizable output sentinel.
 * They do not reproduce processor formulas, expose mutable storage, register a
 * test executable, or form a production API.
 */

// Numerical tolerance used only for fixed initialization golden values.
constexpr double kTolerance = 1e-12;

/**
 * Complete by-value processor snapshot for D2-6 fault atomicity checks.
 *
 * The three component snapshots jointly cover every private field plus the
 * retained capacities of both planned reusable buffers.
 */
struct CompleteImuProcessorSnapshot {
  // Initialization, configuration-noise, and anchor state.
  core::ImuProcessorInitializationSnapshot initialization;
  // Retained pose/point buffer sizes and capacities.
  core::ImuProcessorStorageSnapshot storage;
  // Process noise, extrinsic values, and complete retained cache contents.
  core::ImuProcessorOwnedStateSnapshot owned;
};

// Stops the current IMU test with one precise diagnostic.
void require(bool condition, const std::string& message);

// Compares one finite scalar using the initialization tolerance.
void requireNear(
    double actual,
    double expected,
    const std::string& message);

// Initializes the IKFoM process callbacks without a measurement callback.
void initializeFilter(core::ImuFilter& filter);

// Initializes every visible IKFoM field and P with distinctive finite values.
void initializeDistinctFilter(core::ImuFilter& filter);

// Builds one value-semantic grouped IMU sample.
core::GroupedImuSample makeImu(
    double timestamp_seconds,
    const std::array<double, 3>& acceleration,
    const std::array<double, 3>& angular_velocity =
        {0.0, 0.0, 0.0});

// Builds one exclusive measurement group, optionally with a null cloud.
core::MeasurementGroup makeGroup(
    double begin_time_seconds,
    double end_time_seconds,
    std::vector<core::GroupedImuSample> imu_samples,
    bool has_cloud = true);

// Writes one recognizable point and metadata set to caller output.
void setOutputSentinel(core::ImuPointCloud& output);

// Verifies that initialization or a fault did not touch caller output.
void requireOutputSentinel(
    const core::ImuPointCloud& output,
    const std::string& message);

// Verifies one processor result and its optional completion timestamp.
void requireResult(
    const core::ImuProcessResult& result,
    core::ImuProcessStatus expected_status,
    std::optional<double> expected_end_time,
    const std::string& message,
    bool expected_initialization_completed = false);

// Compares every IKFoM state field and covariance entry.
void requireFiltersEqual(
    const core::ImuFilter& actual,
    const core::ImuFilter& expected,
    const std::string& message);

// Compares every field in two read-only initialization snapshots.
void requireInitializationSnapshotsEqual(
    const core::ImuProcessorInitializationSnapshot& actual,
    const core::ImuProcessorInitializationSnapshot& expected,
    const std::string& message);

// Compares both planned reusable-buffer sizes and retained capacities.
void requireStorageSnapshotsEqual(
    const core::ImuProcessorStorageSnapshot& actual,
    const core::ImuProcessorStorageSnapshot& expected,
    const std::string& message);

// Compares owned configuration, pose-cache, point fields, and PCL metadata.
void requireOwnedStateSnapshotsEqual(
    const core::ImuProcessorOwnedStateSnapshot& actual,
    const core::ImuProcessorOwnedStateSnapshot& expected,
    const std::string& message);

// Captures every processor field and retained reusable-buffer capacity.
CompleteImuProcessorSnapshot snapshotProcessor(
    const core::ImuProcessor& processor);

// Compares every processor field and retained reusable-buffer capacity.
void requireProcessorSnapshotsEqual(
    const CompleteImuProcessorSnapshot& actual,
    const CompleteImuProcessorSnapshot& expected,
    const std::string& message);

// Returns one valid nontrivial first-initialization group.
core::MeasurementGroup makeGoldenInitializationGroup();

}  // namespace test_support
}  // namespace fast_lio

#endif  // FAST_LIO_TEST_IMU_PROCESSOR_TEST_SUPPORT_HPP
