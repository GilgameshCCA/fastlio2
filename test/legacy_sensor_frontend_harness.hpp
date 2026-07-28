#ifndef FAST_LIO_TEST_LEGACY_SENSOR_FRONTEND_HARNESS_HPP
#define FAST_LIO_TEST_LEGACY_SENSOR_FRONTEND_HARNESS_HPP

#include "legacy_reference_fixture_types.hpp"

#include <cstddef>
#include <memory>
#include <utility>
#include <vector>

/**
 * Public test-only legacy frontend characterization wrapper.
 *
 * Usage example:
 *   LegacySensorFrontendHarness harness;
 *   harness.pushImu(1.0);
 *   const LegacyFrontendState state = harness.state();
 *
 * This header exposes copied value observations only. Its implementation
 * forwards to the unique private legacy bridge; callers must not include that
 * bridge, access old globals, or use this wrapper from production code.
 */
namespace fast_lio {
namespace test {

/**
 * Drives the original ROS 1 callbacks and sync_packages() implementation.
 *
 * Contract:
 * - Exactly one harness may be active because the legacy node uses globals.
 * - reset() restores only input/synchronization globals exercised here.
 * - queueProcessedLidar() is a test seam for the already-preprocessed queue;
 *   callback behavior is exercised separately through pushEmptyLidar().
 * - The harness must never be installed or used by production code.
 */
class LegacySensorFrontendHarness {
 public:
  // Constructs a harness with the legacy input/sync globals reset.
  LegacySensorFrontendHarness();

  // Releases the opaque forwarding implementation.
  ~LegacySensorFrontendHarness();

  // Public wrappers cannot share the unique old process-global frontend.
  LegacySensorFrontendHarness(const LegacySensorFrontendHarness&) = delete;
  LegacySensorFrontendHarness& operator=(
      const LegacySensorFrontendHarness&) = delete;

  // Restores the legacy input and synchronization globals to startup values.
  void reset();

  // Applies the startup-only fixed-offset and self-sync configuration.
  void setTimeConfiguration(bool self_sync, double fixed_offset_seconds);

  // Replaces the real callback's Mid-360 preprocessor with this configuration.
  void setPreprocessConfiguration(
      const LegacyPreprocessConfiguration& configuration);

  // Sets the legacy scan-duration accumulator for branch characterization.
  void setScanStatistics(double mean_seconds, int sample_count);

  // Runs the production IMU callback and returns its queued corrected time.
  double pushImu(double raw_time_seconds);

  // Runs the production IMU callback with all fixture-defined numeric fields.
  double pushImu(const LegacyRawImuSample& sample);

  // Runs the production LiDAR callback with one valid empty Livox message.
  void pushEmptyLidar(double raw_time_seconds);

  // Runs the production LiDAR callback with complete raw Mid-360 points.
  void pushLidar(
      double raw_time_seconds,
      const std::vector<LegacyRawMid360Point>& points);

  // Applies metadata and normals to the newest already-preprocessed test cloud.
  void overrideNewestLidarCloud(
      const LegacyPointCloudOverride& override_values);

  // Queues one already-preprocessed legacy LiDAR frame for sync_packages().
  void queueProcessedLidar(
      double begin_time_seconds,
      const std::vector<float>& offsets_ms);

  // Calls the production legacy sync_packages() once and copies its result.
  LegacyMeasurementObservation trySync();

  // Copies the task 1.1 legacy synchronization state without modifying it.
  LegacyFrontendState state() const;

  // Runs the production equal-offset comparator and std::sort call.
  LegacySortObservation sortByOffset(
      const std::vector<std::pair<float, int>>& points) const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace test
}  // namespace fast_lio

#endif  // FAST_LIO_TEST_LEGACY_SENSOR_FRONTEND_HARNESS_HPP
