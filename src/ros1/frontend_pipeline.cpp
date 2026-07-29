#include "ros1/frontend_pipeline.hpp"

#include "ros1/mid360_message_adapter.hpp"

#include <cmath>

namespace fast_lio {
namespace ros1 {
namespace {

// Clears only the callback aggregate after one complete spin reduction.
void clearPendingEvents(EpochCoordinatorState& state) {
  state.pending_frontend_result = false;
  state.pending_latest_epoch_id = state.frontend_epoch_id;
  state.pending_rejection = false;
  state.pending_eviction = false;
  state.pending_self_sync_reset = false;
  state.pending_other_reset = false;
}

// Enters the terminal X state and returns the matching spin action.
SpinAction latchSpinFault(EpochCoordinatorState& state) {
  state.fault_latched = true;
  clearPendingEvents(state);
  return SpinAction::kFaultLatched;
}

}  // namespace

// Maps existing ROS parameter values without adding capacity parameters.
core::SensorFrontendConfig makeSensorFrontendConfig(
    bool feature_enabled,
    int scan_lines,
    double blind,
    int point_filter_num,
    bool self_sync_enabled,
    double fixed_lidar_to_imu_offset_seconds) {
  core::SensorFrontendConfig config;
  config.preprocessing = makeMid360PreprocessorConfig(
      feature_enabled, scan_lines, blind, point_filter_num);
  config.self_sync_enabled = self_sync_enabled;
  config.fixed_lidar_to_imu_offset_seconds =
      fixed_lidar_to_imu_offset_seconds;
  return config;
}

// Aggregates one callback result while preserving every X/F signal.
void recordFrontendPushResult(
    EpochCoordinatorState& state,
    const core::PushResult& result) {
  state.pending_frontend_result = true;
  state.pending_latest_epoch_id = result.epoch_id;
  state.pending_rejection =
      state.pending_rejection ||
      result.status == core::PushStatus::kRejected;
  state.pending_eviction =
      state.pending_eviction ||
      result.status == core::PushStatus::kAcceptedWithLidarEviction;
  if (!result.reset_reason.has_value()) {
    return;
  }
  if (*result.reset_reason == core::ResetReason::kSelfSyncEstablished) {
    state.pending_self_sync_reset = true;
    return;
  }
  state.pending_other_reset = true;
}

// Aggregates a conversion failure before the input reaches the core frontend.
void recordAdapterRejection(EpochCoordinatorState& state) {
  ++state.adapter_rejection_count;
  state.pending_rejection = true;
}

// Applies D2-5 once after all callbacks from the current spin have run.
SpinAction coordinateAfterSpinOnce(EpochCoordinatorState& state) {
  if (state.pending_frontend_result) {
    state.frontend_epoch_id = state.pending_latest_epoch_id;
  }
  if (state.fault_latched) {
    return latchSpinFault(state);
  }

  const bool input_loss_after_start =
      state.processor_received_group &&
      (state.pending_rejection || state.pending_eviction);
  const bool epoch_fault =
      state.pending_other_reset ||
      (state.processor_received_group && state.pending_self_sync_reset);
  if (input_loss_after_start || epoch_fault) {
    return latchSpinFault(state);
  }

  clearPendingEvents(state);
  return SpinAction::kContinue;
}

// Owns group epoch validation and the single process-first skip transition.
MeasurementAction coordinateMeasurement(
    EpochCoordinatorState& state,
    const core::MeasurementResult& result,
    core::ImuProcessor& processor) {
  if (state.fault_latched) {
    return MeasurementAction::kFaultLatched;
  }
  if (state.pending_frontend_result ||
      state.pending_rejection ||
      state.pending_eviction ||
      state.pending_self_sync_reset ||
      state.pending_other_reset) {
    state.fault_latched = true;
    return MeasurementAction::kFaultLatched;
  }
  if (result.status == core::MeasurementStatus::kNotReady) {
    if (!result.measurement.has_value()) {
      return MeasurementAction::kWait;
    }
    state.fault_latched = true;
    return MeasurementAction::kFaultLatched;
  }
  if (result.status == core::MeasurementStatus::kFault ||
      !result.measurement.has_value()) {
    state.fault_latched = true;
    return MeasurementAction::kFaultLatched;
  }

  const core::MeasurementGroup& measurement = *result.measurement;
  if (result.epoch_id != state.frontend_epoch_id ||
      measurement.epoch_id != state.frontend_epoch_id ||
      !std::isfinite(measurement.lidar_begin_time_seconds)) {
    state.fault_latched = true;
    return MeasurementAction::kFaultLatched;
  }
  if (state.first_measurement) {
    state.first_lidar_time_seconds =
        measurement.lidar_begin_time_seconds;
    processor.setFirstLidarTime(
        *state.first_lidar_time_seconds);
    state.first_measurement = false;
    return MeasurementAction::kSkipFirst;
  }
  if (!state.first_lidar_time_seconds.has_value()) {
    state.fault_latched = true;
    return MeasurementAction::kFaultLatched;
  }

  state.processor_received_group = true;
  return MeasurementAction::kProcess;
}

// Accepts only initialization-without-end or exact propagated completion.
ProcessAction coordinateImuProcessResult(
    EpochCoordinatorState& state,
    const core::MeasurementGroup& measurement,
    const core::ImuProcessResult& result) {
  if (state.fault_latched ||
      !state.processor_received_group ||
      measurement.epoch_id != state.frontend_epoch_id) {
    state.fault_latched = true;
    return ProcessAction::kFaultLatched;
  }
  if (result.status == core::ImuProcessStatus::kInitializing) {
    if (!state.propagation_completed &&
        !result.processed_end_time_seconds.has_value()) {
      return ProcessAction::kInitializingContinue;
    }
    state.fault_latched = true;
    return ProcessAction::kFaultLatched;
  }
  if (result.initialization_completed) {
    state.fault_latched = true;
    return ProcessAction::kFaultLatched;
  }
  if (result.status == core::ImuProcessStatus::kPropagatedToEnd &&
      result.processed_end_time_seconds.has_value() &&
      std::isfinite(*result.processed_end_time_seconds) &&
      *result.processed_end_time_seconds ==
          measurement.lidar_end_time_seconds) {
    state.propagation_completed = true;
    return ProcessAction::kRunDownstream;
  }

  state.fault_latched = true;
  return ProcessAction::kFaultLatched;
}

}  // namespace ros1
}  // namespace fast_lio
