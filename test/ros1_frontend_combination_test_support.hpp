#ifndef FAST_LIO_TEST_ROS1_FRONTEND_COMBINATION_TEST_SUPPORT_HPP
#define FAST_LIO_TEST_ROS1_FRONTEND_COMBINATION_TEST_SUPPORT_HPP

#include "fast_lio/core/sensor_frontend.hpp"
#include "ros1/frontend_pipeline.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>

namespace fast_lio {
namespace ros1_combination_test {

/**
 * Shared test-only support for deterministic ROS 1 frontend combinations.
 *
 * CombinationFixture owns one production frontend/coordinator plus both the
 * retained direct-processor test seam and the complete MappingEngine path.
 * The helper functions construct only deterministic inputs and invoke
 * production decisions; they do not duplicate epoch rules, propagation-end
 * validation, mapping, publishing, or recovery behavior.
 *
 * This module is linked only into ros1_frontend_pipeline_test. It is not a
 * production API, is not installed, and must not be used by the ROS node.
 */

// Integer ROS time unit used by all deterministic synthetic messages.
inline constexpr std::int64_t kNanosecondsPerSecond = 1000000000;
// Exact 1/128-second interval used by normal synthetic input.
inline constexpr std::int64_t kFrameStepNanoseconds = 7812500;
// Exact fixed offset supplied through the production parameter mapper.
inline constexpr std::int64_t kFixedOffsetNanoseconds = 125000000;
// Placeholder plus one valid Livox point for the non-feature path.
inline constexpr std::size_t kNormalLidarSourcePoints = 2;
// Placeholder plus a nine-point plane for complete mapping combinations.
inline constexpr std::size_t kMappingLidarSourcePoints = 10;
// Fixed stationary acceleration used by successful processor paths.
inline constexpr std::array<double, 3> kGravityAcceleration{
    0.0, 0.0, -9.81};
// Deliberate zero-norm acceleration used by the real processor fault case.
inline constexpr std::array<double, 3> kZeroAcceleration{
    0.0, 0.0, 0.0};

// Stops the combination test with one precise diagnostic.
void require(bool condition, const std::string& message);

/**
 * Owns one complete production frontend path for a single test scenario.
 *
 * Every accepted callback result is recorded through the production seam.
 * Tests explicitly end each synthetic spin before fetching and explicitly
 * coordinate every fetched group and processor result.
 */
class CombinationFixture {
 public:
  // Constructs fresh frontend, coordinator, processor, and mapping owners.
  explicit CombinationFixture(core::SensorFrontendConfig config);

  // Adapts and records one valid Livox callback.
  core::PushResult pushLidar(
      std::int64_t timestamp_nanoseconds,
      std::size_t source_point_count = kNormalLidarSourcePoints);

  // Adapts and records one valid IMU callback.
  core::PushResult pushImu(
      std::int64_t timestamp_nanoseconds,
      const std::array<double, 3>& acceleration =
          kGravityAcceleration);

  // Records an actual IMU-adapter rejection for one non-finite message.
  void recordNonFiniteImuRejection(
      std::int64_t timestamp_nanoseconds);

  // Reduces all callback observations from the current synthetic spin.
  ros1::SpinAction finishSpin();

  // Fetches one frontend result and records the number of fetch attempts.
  core::MeasurementResult fetch();

  // Coordinates one fetched result through the production first-frame seam.
  ros1::MeasurementAction coordinateMeasurement(
      const core::MeasurementResult& result);

  // Processes one moved group with the real internal IMU processor.
  core::ImuProcessResult process(
      const core::MeasurementGroup& measurement);

  // Coordinates one real or deliberately corrupted processor proof.
  ros1::ProcessAction coordinateProcess(
      const core::MeasurementGroup& measurement,
      const core::ImuProcessResult& result);

  // Processes one group through the complete production MappingEngine.
  core::MappingResult processMapping(
      const core::MeasurementGroup& measurement);

  // Coordinates one real or deliberately corrupted mapping-engine result.
  ros1::ProcessAction coordinateMapping(
      const core::MeasurementGroup& measurement,
      const core::MappingResult& result);

  // Returns the exact production configuration used by this fixture.
  const core::SensorFrontendConfig& config() const;

  // Returns a value snapshot of durable production coordinator state.
  ros1::EpochCoordinatorSnapshot state() const;

  // Returns the caller-owned processor output cloud.
  const core::ImuPointCloud& output() const;

  // Returns how many frontend acquisition attempts the scenario performed.
  std::size_t fetchCount() const;

 private:
  core::SensorFrontendConfig config_;
  core::SensorFrontend frontend_;
  ros1::EpochCoordinatorState state_;
  core::ImuProcessor processor_;
  core::ImuFilter filter_;
  core::ImuPointCloud output_;
  core::MappingEngine mapping_engine_;
  std::size_t fetch_count_ = 0;
};

// Couples one real processor result with its production coordination action.
struct CoordinatedProcessResult {
  // Result returned by the real internal processor.
  core::ImuProcessResult result;
  // Action returned by the production epoch coordinator.
  ros1::ProcessAction action;
};

// Couples one real MappingEngine result with production coordination.
struct CoordinatedMappingResult {
  // Result returned by the complete synchronous mapping engine.
  core::MappingResult result;
  // Action returned by the production epoch coordinator.
  ros1::ProcessAction action;
};

// Fetches one ready group and applies the production measurement coordinator.
core::MeasurementResult takeReady(
    CombinationFixture& fixture,
    ros1::MeasurementAction expected_action,
    const std::string& label);

// Runs the real processor and immediately applies production result handling.
CoordinatedProcessResult processReady(
    CombinationFixture& fixture,
    const core::MeasurementGroup& measurement);

// Runs MappingEngine and immediately applies production result handling.
CoordinatedMappingResult processMappingReady(
    CombinationFixture& fixture,
    const core::MeasurementGroup& measurement);

// Maps the normal fixed-offset test inputs through the production factory.
core::SensorFrontendConfig makeFixedOffsetConfig();

// Maps the self-synchronizing test inputs through the production factory.
core::SensorFrontendConfig makeSelfSyncConfig();

// Pushes one fixed-offset LiDAR/IMU pair without ending the current spin.
void pushFixedOffsetPair(
    CombinationFixture& fixture,
    std::int64_t lidar_timestamp_nanoseconds,
    const std::array<double, 3>& acceleration =
        kGravityAcceleration,
    std::size_t source_point_count = kNormalLidarSourcePoints);

// Reaches the real processor once while preserving initialization state.
void startFixedOffsetProcessing(
    CombinationFixture& fixture,
    std::int64_t base_nanoseconds);

// Proves at compile time that no production C/recovery surface exists.
void verifyNoProductionRecoverySurface();

}  // namespace ros1_combination_test
}  // namespace fast_lio

#endif  // FAST_LIO_TEST_ROS1_FRONTEND_COMBINATION_TEST_SUPPORT_HPP
