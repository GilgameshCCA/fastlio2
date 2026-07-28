#ifndef FAST_LIO_TEST_LEGACY_REFERENCE_RUNTIME_HPP
#define FAST_LIO_TEST_LEGACY_REFERENCE_RUNTIME_HPP

#include "legacy_reference_fixture_types.hpp"

#include <memory>
#include <vector>

/**
 * Public test-only wrapper for one fresh legacy reference runtime.
 *
 * Usage example:
 *   LegacyReferenceRuntime runtime(configuration);
 *   runtime.pushImu(sample);
 *   const auto action = runtime.poll(expected_action, false);
 *
 * The wrapper exposes copied value observations only and forwards to the
 * unique private bridge. It does not expose old globals, MeasureGroup,
 * ImuProcess, IKFoM, ROS, or PCL types. Production code must not include,
 * install, or link this generation-only interface.
 */
namespace fast_lio {
namespace test {

/**
 * Owns a fresh old processor, local IKFoM, output cloud, and coordinator.
 *
 * The legacy void Process API remains observable only as processor_called and
 * output-written evidence; no new processor result state is fabricated.
 */
class LegacyReferenceRuntime {
 public:
  // Constructs all old runtime objects from the complete logical initial state.
  explicit LegacyReferenceRuntime(
      const LegacyReferenceConfiguration& configuration);

  // Releases the opaque runtime forwarding implementation.
  ~LegacyReferenceRuntime();

  // Public wrappers cannot share one old global frontend or local filter.
  LegacyReferenceRuntime(const LegacyReferenceRuntime&) = delete;
  LegacyReferenceRuntime& operator=(const LegacyReferenceRuntime&) = delete;

  // Sends one IMU through the real callback and returns corrected time.
  double pushImu(const LegacyRawImuSample& sample);

  // Sends one complete Mid-360 frame through the real callback.
  void pushLidar(
      double timestamp_seconds,
      const std::vector<LegacyRawMid360Point>& points);

  // Applies the metadata/normal preservation probe after preprocessing.
  void overrideNewestLidarCloud(
      const LegacyPointCloudOverride& override_values);

  // Runs one sync/coordinator action and verifies its protocol expectation.
  LegacyReferenceActionObservation poll(
      LegacyCoordinatorAction expected_action,
      bool expected_output_written);

  // Copies the complete current IKFoM state and 23x23 covariance.
  LegacyFilterObservation filterState() const;

  // Copies the current frontend queues, pending frame, and statistics.
  LegacyFrontendState frontendState() const;

  // Copies the current test-local first-scan coordinator state.
  LegacyCoordinatorObservation coordinatorState() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace test
}  // namespace fast_lio

#endif  // FAST_LIO_TEST_LEGACY_REFERENCE_RUNTIME_HPP
