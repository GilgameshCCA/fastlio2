#ifndef FAST_LIO_TEST_FAST_LIO_CORE_INTEGRATION_TEST_SUPPORT_HPP
#define FAST_LIO_TEST_FAST_LIO_CORE_INTEGRATION_TEST_SUPPORT_HPP

#include "fast_lio/core/fast_lio_core.hpp"
#include "mapping_engine.hpp"
#include "sensor_frontend_fixture_data.hpp"

#include <array>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <mutex>
#include <optional>
#include <vector>

namespace fast_lio {
namespace core {
namespace test {

/**
 * Deep value copy of one synchronous eligible MappingEngine result.
 *
 * The fixture-side copy owns point storage so it can outlive the synchronous
 * engine's short views. It contains no production logic and is never installed.
 */
struct ExpectedFrameResult {
  MappingPropagationProof propagation;
  double session_relative_lidar_begin_time_seconds = 0.0;
  MappingStateSnapshot pre_update_state;
  MappingStateSnapshot post_update_state;
  std::array<double, 36> current_odometry_covariance{};
  MappingStatistics statistics;
  std::array<std::vector<MeasurementGroup::Point>, 5> points;
  std::array<MappingCloudMetadata, 5> metadata;
};

/**
 * Minimal synchronous composition used as the Phase-4 numerical oracle.
 *
 * It delegates preprocessing and estimation to the existing production
 * SensorFrontend and MappingEngine. The only orchestration encoded here is
 * the frozen first-ready-group time anchor from the Phase-4 characterization.
 */
class SynchronousCoreReference {
 public:
  // Constructs isolated synchronous modules from the same core config.
  explicit SynchronousCoreReference(
      const FastLioCoreConfig& config);

  // Transfers one raw LiDAR frame to the synchronous frontend.
  PushResult pushLidar(Mid360Frame frame);

  // Copies one raw IMU sample to the synchronous frontend.
  PushResult pushImu(ImuSample sample);

  // Attempts one frozen synchronous drain and optional mapping call.
  std::optional<MappingResult> drain();

 private:
  SensorFrontend frontend_;
  MappingEngine mapping_;
  std::optional<double> first_lidar_time_seconds_;
};

/**
 * Thread-safe FIFO retaining move-only results delivered by the core worker.
 */
class IntegrationResultQueue {
 public:
  // Moves one callback result into the FIFO.
  void push(FrameResultLease&& lease);

  // Waits for and removes the oldest result with a bounded deadline.
  FrameResultLease waitAndPop();

  // Returns the current retained result count.
  std::size_t size() const;

 private:
  mutable std::mutex mutex_;
  std::condition_variable condition_;
  std::deque<FrameResultLease> leases_;
};

// Returns one ten-source-point, nine-output-point mapping frame.
Mid360Frame makeIntegrationMappingFrame(double timestamp_seconds);

// Waits until the worker settles after one accepted public input.
void waitForIntegrationWorkerCycle(std::uint64_t prior_idle_waits);

// Deep-copies every non-timing value from one eligible mapping result.
ExpectedFrameResult copyExpectedFrame(const MappingResult& result);

// Compares every scalar, state, covariance, statistic, point, and metadata.
void requireFrameMatches(
    const FrameResult& actual,
    const ExpectedFrameResult& expected,
    std::uint8_t output_mask,
    std::uint64_t expected_session_id);

}  // namespace test
}  // namespace core
}  // namespace fast_lio

#endif  // FAST_LIO_TEST_FAST_LIO_CORE_INTEGRATION_TEST_SUPPORT_HPP
