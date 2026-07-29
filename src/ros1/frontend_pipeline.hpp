#ifndef FAST_LIO_ROS1_FRONTEND_PIPELINE_HPP
#define FAST_LIO_ROS1_FRONTEND_PIPELINE_HPP

#include "fast_lio/core/sensor_frontend.hpp"
#include "imu_processor.hpp"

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
 * - coordinateMeasurement() owns the process-first group skip, synchronizes
 *   the processor reference time, and records receipt before kProcess.
 * - coordinateImuProcessResult() distinguishes initialization from verified
 *   frame-end propagation and latches faults immediately.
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
 *     auto action = coordinateMeasurement(state, result, processor);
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
 * Single-owner ROS 1 epoch coordination state.
 *
 * The first seven fields are durable main-loop state. Pending fields are an
 * aggregate of the current spinOnce() callbacks and are cleared only by
 * coordinateAfterSpinOnce(). Callers may inspect durable fields but must use
 * the production functions to record and reduce events.
 */
struct EpochCoordinatorState {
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

  // Whether this spin reported at least one frontend push result.
  bool pending_frontend_result = false;
  // Epoch carried by the latest push result in this spin.
  std::uint64_t pending_latest_epoch_id = 0;
  // At least one adapter or frontend input rejection occurred this spin.
  bool pending_rejection = false;
  // At least one complete LiDAR frame was evicted this spin.
  bool pending_eviction = false;
  // At least one self-synchronization F occurred this spin.
  bool pending_self_sync_reset = false;
  // At least one non-self-sync F occurred this spin.
  bool pending_other_reset = false;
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
    const core::MeasurementResult& result,
    core::ImuProcessor& processor);

// Validates the processor result before any downstream early-return branch.
ProcessAction coordinateImuProcessResult(
    EpochCoordinatorState& state,
    const core::MeasurementGroup& measurement,
    const core::ImuProcessResult& result);

}  // namespace ros1
}  // namespace fast_lio

#endif  // FAST_LIO_ROS1_FRONTEND_PIPELINE_HPP
