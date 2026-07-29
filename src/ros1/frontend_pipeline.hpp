#ifndef FAST_LIO_ROS1_FRONTEND_PIPELINE_HPP
#define FAST_LIO_ROS1_FRONTEND_PIPELINE_HPP

#include "fast_lio/core/sensor_frontend.hpp"
#include "imu_processor.hpp"
#include "mapping_engine.hpp"

#include <cstdint>
#include <optional>

namespace fast_lio {
namespace ros1 {

/**
 * Minimal production seam between ROS 1 callbacks, the synchronous frontend,
 * and the internal IMU processor.
 *
 * Public build-tree interface:
 * - makeSensorFrontendConfig() maps the six existing node parameter values
 *   used by the frontend while preserving fixed core capacity defaults.
 * - recordFrontendPushResult() and recordAdapterRejection() only aggregate
 *   callback observations until coordinateAfterSpinOnce().
 * - coordinateMeasurement() owns the process-first group skip, retains its
 *   node reference time, and records receipt before kProcess.
 * - coordinateImuProcessResult() distinguishes initialization from verified
 *   frame-end propagation and latches faults immediately.
 * - coordinateMappingResult() validates only mapping proof identity/epoch and
 *   leaves exact processor end-time authority inside MappingEngine.
 *
 * A latched fault is terminal and forbids later measurement processing. The
 * only frontend epoch transition allowed before processor receipt is
 * self-synchronization establishment; after receipt, rejection, eviction, any
 * epoch transition, frontend/processor fault, epoch mismatch, or invalid
 * processed-end proof latches X. Same-spin observations are reduced after
 * all callbacks, with X dominating F and the latest epoch retained.
 *
 * Example:
 *   recordFrontendPushResult(state, frontend.pushImu(sample));
 *   if (coordinateAfterSpinOnce(state) == SpinAction::kContinue) {
 *     auto result = frontend.tryGetMeasurement();
 *     auto action = coordinateMeasurement(state, result);
 *   }
 *
 * This seam is internal and is not installed. It has no recovery/reset/C API,
 * does not own the frontend, processor, EKF, map, messages, queues, or logs,
 * and must not perform preprocessing, clock correction, IMU math, or
 * downstream mapping.
 */

// Result of reducing every callback observation from one spinOnce() call.
enum class SpinAction {
  kContinue,
  kFaultLatched,
};

// Main-loop action for one non-blocking frontend measurement result.
enum class MeasurementAction {
  kWait,
  kSkipFirst,
  kProcess,
  kFaultLatched,
};

// Main-loop action immediately after one internal processor call.
enum class ProcessAction {
  kInitializingContinue,
  kRunDownstream,
  kFaultLatched,
};

/**
 * Read-only durable snapshot of ROS 1 epoch coordination.
 *
 * The snapshot never exposes callback aggregates and cannot mutate the owning
 * coordinator. Callers obtain it only through EpochCoordinatorState::snapshot().
 */
struct EpochCoordinatorSnapshot {
  // Latest frontend epoch accepted by the main loop.
  std::uint64_t frontend_epoch_id = 0;
  // True until the single process-first ready group has been skipped.
  bool first_measurement = true;
  // Process-first LiDAR begin time, absent until the first ready group.
  std::optional<double> first_lidar_time_seconds;
  // True before calling the processor for its first measurement group.
  bool processor_received_group = false;
  // True after the first verified propagated-to-end processor result.
  bool propagation_completed = false;
  // Terminal D2-5 X state; no later group may be processed.
  bool fault_latched = false;
  // Cumulative conversion-layer rejections not counted by SensorFrontend.
  std::uint64_t adapter_rejection_count = 0;
};

/**
 * Single-owner ROS 1 epoch coordination state.
 *
 * Durable and pending fields are private. Callback observations and main-loop
 * transitions may be changed only by the production coordination functions;
 * tests and the ROS node may inspect a value snapshot but cannot inject state.
 */
class EpochCoordinatorState {
 public:
  // Constructs the startup epoch with no pending observations.
  EpochCoordinatorState() = default;

  // Copies the durable main-loop state without exposing pending aggregates.
  EpochCoordinatorSnapshot snapshot() const noexcept;

 private:
  friend void recordFrontendPushResult(
      EpochCoordinatorState& state,
      const core::PushResult& result);
  friend void recordAdapterRejection(EpochCoordinatorState& state);
  friend SpinAction coordinateAfterSpinOnce(EpochCoordinatorState& state);
  friend MeasurementAction coordinateMeasurement(
      EpochCoordinatorState& state,
      const core::MeasurementResult& result);
  friend ProcessAction coordinateImuProcessResult(
      EpochCoordinatorState& state,
      const core::MeasurementGroup& measurement,
      const core::ImuProcessResult& result);
  friend ProcessAction coordinateMappingResult(
      EpochCoordinatorState& state,
      const core::MeasurementGroup& measurement,
      const core::MappingResult& result);

  // Clears only the callback aggregate after one complete spin reduction.
  void clearPendingEvents() noexcept;

  std::uint64_t frontend_epoch_id_ = 0;
  bool first_measurement_ = true;
  std::optional<double> first_lidar_time_seconds_;
  bool processor_received_group_ = false;
  bool propagation_completed_ = false;
  bool fault_latched_ = false;
  std::uint64_t adapter_rejection_count_ = 0;

  bool pending_frontend_result_ = false;
  std::uint64_t pending_latest_epoch_id_ = 0;
  bool pending_rejection_ = false;
  bool pending_eviction_ = false;
  bool pending_self_sync_reset_ = false;
  bool pending_other_reset_ = false;
};

// Maps existing node values to frontend configuration and fixed capacities.
core::SensorFrontendConfig makeSensorFrontendConfig(
    bool feature_enabled,
    int scan_lines,
    double blind,
    int point_filter_num,
    bool self_sync_enabled,
    double fixed_lidar_to_imu_offset_seconds);

// Records one frontend push result without coordinating it inside a callback.
void recordFrontendPushResult(
    EpochCoordinatorState& state,
    const core::PushResult& result);

// Records a conversion-layer rejection that has no frontend PushResult.
void recordAdapterRejection(EpochCoordinatorState& state);

// Reduces the complete spin batch, retaining the latest epoch and X priority.
SpinAction coordinateAfterSpinOnce(EpochCoordinatorState& state);

// Selects wait, process-first skip, processing, or terminal fault for a group.
MeasurementAction coordinateMeasurement(
    EpochCoordinatorState& state,
    const core::MeasurementResult& result);

// Validates the processor result before any downstream early-return branch.
ProcessAction coordinateImuProcessResult(
    EpochCoordinatorState& state,
    const core::MeasurementGroup& measurement,
    const core::ImuProcessResult& result);

// Validates mapping fault/initialization or proof identity without reprocessing.
ProcessAction coordinateMappingResult(
    EpochCoordinatorState& state,
    const core::MeasurementGroup& measurement,
    const core::MappingResult& result);

}  // namespace ros1
}  // namespace fast_lio

#endif  // FAST_LIO_ROS1_FRONTEND_PIPELINE_HPP
