#ifndef FAST_LIO_CORE_SENSOR_FRONTEND_RUNTIME_ACCESS_HPP
#define FAST_LIO_CORE_SENSOR_FRONTEND_RUNTIME_ACCESS_HPP

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>

#include "fast_lio/core/measurement_group.hpp"
#include "fast_lio/core/sensor_frontend.hpp"

namespace fast_lio {
namespace core {

/**
 * Frontend-classified continuity cause consumed only by the top-level runtime.
 */
enum class FrontendContinuityCause {
  kNone,
  kInputRejected,
  kLidarRawTimeRollback,
  kImuRawTimeRollback,
  kImuRawTimeGap,
  kLidarCapacity,
  kImuCapacity,
  kLidarEviction,
  kSelfSyncEstablished,
};

/**
 * Sole legal input state transferred into a fresh estimation session.
 *
 * Exactly one trigger value is present for accepted rollback, gap, capacity,
 * eviction, or self-sync transitions. Invalid rejection has no bootstrap.
 */
struct FrontendSessionBootstrap {
  // One legal trigger frame or IMU value, never an old queued value.
  std::optional<Mid360Frame> lidar;
  std::optional<ImuSample> imu;
  // Established self-sync offset carried only with its trigger LiDAR.
  std::optional<double> auto_offset_seconds;
};

/**
 * Classified result extracted immediately after one anchored push.
 */
struct FrontendContinuityTransition {
  // Closed reason interpreted by the top-level session coordinator.
  FrontendContinuityCause cause = FrontendContinuityCause::kNone;
  // Present only when a legal trigger must enter the candidate once.
  std::optional<FrontendSessionBootstrap> bootstrap;
};

/**
 * Identity of one raw frame extracted for lock-free preprocessing.
 */
struct FrontendPreprocessingToken {
  // Frontend epoch and lifetime-unique extraction sequence.
  std::uint64_t epoch_id = 0;
  std::uint64_t sequence = 0;
};

/**
 * Exclusive raw input and scan-statistics snapshot prepared under owner lock.
 */
struct FrontendPreprocessingTask {
  // Identity checked again when the processed candidate is committed.
  FrontendPreprocessingToken token;
  // Raw source frame exclusively owned by the worker.
  Mid360Frame frame;
  // Scan-duration accumulator copied at extraction.
  double mean_scan_time_seconds = 0.0;
  std::size_t scan_statistics_count = 0;
};

/**
 * Processed candidate returned by the sole worker outside the owner lock.
 */
struct FrontendPreprocessingResult {
  // Original extraction identity and source interval context.
  FrontendPreprocessingToken token;
  double begin_time_seconds = 0.0;
  double end_time_seconds = 0.0;
  std::size_t source_point_count = 0;
  // Wall duration and updated scan-duration accumulator.
  double preprocessing_duration_seconds = 0.0;
  double next_mean_scan_time_seconds = 0.0;
  std::size_t next_scan_statistics_count = 0;
  // Exclusively owned processed cloud.
  std::unique_ptr<MeasurementGroup::PointCloud> cloud;
};

/**
 * Result of validating one processed candidate against current frontend state.
 */
enum class FrontendPreprocessingCommitStatus {
  kCommitted,
  kDiscarded,
};

/**
 * Internal runtime bridge for SensorFrontend's three-part worker protocol.
 *
 * Contract:
 * - prepare() and commit()/tryGetReadyMeasurement() run while the top-level
 *   runtime state lock is held.
 * - preprocess() runs only on the sole core worker with that lock released.
 * - The in-flight raw frame continues to count toward frontend capacities.
 * - commit() accepts a result only when epoch and extraction sequence still
 *   match; stale work is discarded exactly once.
 *
 * Example:
 *   auto task = SensorFrontendRuntimeAccess::prepare(frontend);
 *   if (task) {
 *     auto result =
 *         SensorFrontendRuntimeAccess::preprocess(frontend, std::move(*task));
 *     SensorFrontendRuntimeAccess::commit(frontend, std::move(result));
 *   }
 *
 * This source-tree-only header is not installed. Runtime code must not access
 * SensorFrontend::Impl, duplicate capacity/time formulas, call preprocess()
 * concurrently, or expose these operations to adapters and consumers.
 */
class SensorFrontendRuntimeAccess {
 public:
  // Extracts the classified LiDAR transition and its sole legal trigger.
  static FrontendContinuityTransition extractLidarTransition(
      SensorFrontend& frontend,
      Mid360Frame&& rejected_input);

  // Extracts the classified IMU transition and its sole legal trigger.
  static FrontendContinuityTransition extractImuTransition(
      SensorFrontend& frontend);

  // Applies one legal bootstrap exactly once to a fresh frontend.
  static void applySessionBootstrap(
      SensorFrontend& frontend,
      FrontendSessionBootstrap&& bootstrap);

  // Extracts at most one raw frame and leaves its capacity reservation active.
  static std::optional<FrontendPreprocessingTask> prepare(
      SensorFrontend& frontend);

  // Runs the exactly-once preprocessing and scan-duration calculation.
  static FrontendPreprocessingResult preprocess(
      SensorFrontend& frontend,
      FrontendPreprocessingTask&& task);

  // Commits a matching candidate or discards stale epoch/sequence work.
  static FrontendPreprocessingCommitStatus commit(
      SensorFrontend& frontend,
      FrontendPreprocessingResult&& result);

  // Moves at most one already-preprocessed ready measurement group.
  static MeasurementResult tryGetReadyMeasurement(
      SensorFrontend& frontend);
};

}  // namespace core
}  // namespace fast_lio

#endif  // FAST_LIO_CORE_SENSOR_FRONTEND_RUNTIME_ACCESS_HPP
