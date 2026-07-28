#ifndef FAST_LIO_TEST_LEGACY_SENSOR_FRONTEND_LEGACY_BRIDGE_HPP
#define FAST_LIO_TEST_LEGACY_SENSOR_FRONTEND_LEGACY_BRIDGE_HPP

#include "legacy_reference_fixture_types.hpp"

#include <memory>
#include <utility>
#include <vector>

/**
 * Private opaque bridge declarations for the old ROS node translation unit.
 *
 * Usage example (only from a public wrapper implementation):
 *   internal::LegacyFrontendBridge bridge;
 *   const LegacyFrontendState state = bridge.state();
 *
 * The corresponding .cpp is the sole translation unit allowed to compile the
 * renamed old node, access its globals, or name ImuProcess/IKFoM types. The two
 * facades expose copied value observations only; they never expose Measures,
 * deque references, mutable globals, or old implementation types.
 *
 * Production code and unrelated tests must not include this header. Public
 * callers use legacy_sensor_frontend_harness.hpp or
 * legacy_reference_runtime.hpp instead.
 */
namespace fast_lio {
namespace test {
namespace internal {

/**
 * Opaque facade over real legacy callbacks, sync, queues, and sort behavior.
 */
class LegacyFrontendBridge {
 public:
  // Constructs the one active legacy frontend view at startup state.
  LegacyFrontendBridge();

  // Releases only the bridge-owned opaque wrapper state.
  ~LegacyFrontendBridge();

  // A bridge must remain unique because the old frontend owns process globals.
  LegacyFrontendBridge(const LegacyFrontendBridge&) = delete;
  LegacyFrontendBridge& operator=(const LegacyFrontendBridge&) = delete;

  // Restores the exercised old input and synchronization globals.
  void reset();

  // Applies the old fixed-offset and self-sync configuration.
  void setTimeConfiguration(bool self_sync, double fixed_offset_seconds);

  // Replaces the real callback's Mid-360 preprocessor configuration.
  void setPreprocessConfiguration(
      const LegacyPreprocessConfiguration& configuration);

  // Sets the old scan-duration accumulator for branch characterization.
  void setScanStatistics(double mean_seconds, int sample_count);

  // Runs the real IMU callback with a zero-valued measurement body.
  double pushImu(double raw_time_seconds);

  // Runs the real IMU callback with all fixture-defined numeric fields.
  double pushImu(const LegacyRawImuSample& sample);

  // Runs the real LiDAR callback with one valid empty Livox message.
  void pushEmptyLidar(double raw_time_seconds);

  // Runs the real LiDAR callback with complete raw Mid-360 points.
  void pushLidar(
      double raw_time_seconds,
      const std::vector<LegacyRawMid360Point>& points);

  // Applies metadata and normals to the newest preprocessed test cloud.
  void overrideNewestLidarCloud(
      const LegacyPointCloudOverride& override_values);

  // Queues one already-preprocessed cloud for sync characterization.
  void queueProcessedLidar(
      double begin_time_seconds,
      const std::vector<float>& offsets_ms);

  // Calls the real sync_packages() once and copies its observation.
  LegacyMeasurementObservation trySync();

  // Copies complete exercised legacy frontend state without mutable aliases.
  LegacyFrontendState state() const;

  // Runs the real equal-offset comparator and std::sort call.
  LegacySortObservation sortByOffset(
      const std::vector<std::pair<float, int>>& points) const;
};

/**
 * Opaque facade over one fresh frontend, old processor, and local IKFoM.
 */
class LegacyRuntimeBridge {
 public:
  // Constructs all old runtime objects from one complete logical initial state.
  explicit LegacyRuntimeBridge(
      const LegacyReferenceConfiguration& configuration);

  // Releases the bridge-owned frontend, processor, filter, and output cloud.
  ~LegacyRuntimeBridge();

  // Runtime bridges cannot alias one old global frontend or local filter.
  LegacyRuntimeBridge(const LegacyRuntimeBridge&) = delete;
  LegacyRuntimeBridge& operator=(const LegacyRuntimeBridge&) = delete;

  // Sends one IMU through the real callback and returns corrected time.
  double pushImu(const LegacyRawImuSample& sample);

  // Sends one complete Mid-360 frame through the real callback.
  void pushLidar(
      double timestamp_seconds,
      const std::vector<LegacyRawMid360Point>& points);

  // Applies the metadata/normal preservation probe after preprocessing.
  void overrideNewestLidarCloud(
      const LegacyPointCloudOverride& override_values);

  // Runs one sync/coordinator action and verifies its expectation.
  LegacyReferenceActionObservation poll(
      LegacyCoordinatorAction expected_action,
      bool expected_output_written);

  // Copies the complete current IKFoM state and covariance.
  LegacyFilterObservation filterState() const;

  // Copies the current frontend queues, pending frame, and statistics.
  LegacyFrontendState frontendState() const;

  // Copies the current test-local first-scan coordinator state.
  LegacyCoordinatorObservation coordinatorState() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace internal
}  // namespace test
}  // namespace fast_lio

#endif  // FAST_LIO_TEST_LEGACY_SENSOR_FRONTEND_LEGACY_BRIDGE_HPP
