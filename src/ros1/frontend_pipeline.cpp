#include "ros1/frontend_pipeline.hpp"

#include "ros1/mid360_message_adapter.hpp"

#include <cmath>

namespace fast_lio {
namespace ros1 {

// Copies only durable state for node and test observation.
EpochCoordinatorSnapshot EpochCoordinatorState::snapshot() const noexcept {
  return {
      frontend_epoch_id_,
      first_measurement_,
      first_lidar_time_seconds_,
      processor_received_group_,
      propagation_completed_,
      fault_latched_,
      adapter_rejection_count_};
}

// Clears only the callback aggregate after one complete spin reduction.
void EpochCoordinatorState::clearPendingEvents() noexcept {
  pending_frontend_result_ = false;
  pending_latest_epoch_id_ = frontend_epoch_id_;
  pending_rejection_ = false;
  pending_eviction_ = false;
  pending_self_sync_reset_ = false;
  pending_other_reset_ = false;
}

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
  state.pending_frontend_result_ = true;
  state.pending_latest_epoch_id_ = result.epoch_id;
  state.pending_rejection_ =
      state.pending_rejection_ ||
      result.status == core::PushStatus::kRejected;
  state.pending_eviction_ =
      state.pending_eviction_ ||
      result.status == core::PushStatus::kAcceptedWithLidarEviction;
  if (!result.reset_reason.has_value()) {
    return;
  }
  if (*result.reset_reason == core::ResetReason::kSelfSyncEstablished) {
    state.pending_self_sync_reset_ = true;
    return;
  }
  state.pending_other_reset_ = true;
}

// Aggregates a conversion failure before the input reaches the core frontend.
void recordAdapterRejection(EpochCoordinatorState& state) {
  ++state.adapter_rejection_count_;
  state.pending_rejection_ = true;
}

// Applies D2-5 once after all callbacks from the current spin have run.
SpinAction coordinateAfterSpinOnce(EpochCoordinatorState& state) {
  if (state.pending_frontend_result_) {
    state.frontend_epoch_id_ = state.pending_latest_epoch_id_;
  }
  if (state.fault_latched_) {
    state.clearPendingEvents();
    return SpinAction::kFaultLatched;
  }

  const bool input_loss_after_start =
      state.processor_received_group_ &&
      (state.pending_rejection_ || state.pending_eviction_);
  const bool epoch_fault =
      state.pending_other_reset_ ||
      (state.processor_received_group_ && state.pending_self_sync_reset_);
  if (input_loss_after_start || epoch_fault) {
    state.fault_latched_ = true;
    state.clearPendingEvents();
    return SpinAction::kFaultLatched;
  }

  state.clearPendingEvents();
  return SpinAction::kContinue;
}

// Owns group epoch validation and the single process-first skip transition.
MeasurementAction coordinateMeasurement(
    EpochCoordinatorState& state,
    const core::MeasurementResult& result) {
  if (state.fault_latched_) {
    return MeasurementAction::kFaultLatched;
  }
  if (state.pending_frontend_result_ ||
      state.pending_rejection_ ||
      state.pending_eviction_ ||
      state.pending_self_sync_reset_ ||
      state.pending_other_reset_) {
    state.fault_latched_ = true;
    return MeasurementAction::kFaultLatched;
  }
  if (result.status == core::MeasurementStatus::kNotReady) {
    if (!result.measurement.has_value()) {
      return MeasurementAction::kWait;
    }
    state.fault_latched_ = true;
    return MeasurementAction::kFaultLatched;
  }
  if (result.status != core::MeasurementStatus::kReady ||
      !result.measurement.has_value()) {
    state.fault_latched_ = true;
    return MeasurementAction::kFaultLatched;
  }

  const core::MeasurementGroup& measurement = *result.measurement;
  if (result.epoch_id != state.frontend_epoch_id_ ||
      measurement.epoch_id != state.frontend_epoch_id_ ||
      !std::isfinite(measurement.lidar_begin_time_seconds)) {
    state.fault_latched_ = true;
    return MeasurementAction::kFaultLatched;
  }
  if (state.first_measurement_) {
    state.first_lidar_time_seconds_ =
        measurement.lidar_begin_time_seconds;
    state.first_measurement_ = false;
    return MeasurementAction::kSkipFirst;
  }
  if (!state.first_lidar_time_seconds_.has_value()) {
    state.fault_latched_ = true;
    return MeasurementAction::kFaultLatched;
  }

  state.processor_received_group_ = true;
  return MeasurementAction::kProcess;
}

// Accepts only initialization-without-end or exact propagated completion.
ProcessAction coordinateImuProcessResult(
    EpochCoordinatorState& state,
    const core::MeasurementGroup& measurement,
    const core::ImuProcessResult& result) {
  if (state.fault_latched_ ||
      !state.processor_received_group_ ||
      measurement.epoch_id != state.frontend_epoch_id_) {
    state.fault_latched_ = true;
    return ProcessAction::kFaultLatched;
  }
  if (result.status == core::ImuProcessStatus::kInitializing) {
    if (!state.propagation_completed_ &&
        !result.processed_end_time_seconds.has_value()) {
      return ProcessAction::kInitializingContinue;
    }
    state.fault_latched_ = true;
    return ProcessAction::kFaultLatched;
  }
  if (result.initialization_completed) {
    state.fault_latched_ = true;
    return ProcessAction::kFaultLatched;
  }
  if (result.status == core::ImuProcessStatus::kPropagatedToEnd &&
      result.processed_end_time_seconds.has_value() &&
      std::isfinite(*result.processed_end_time_seconds) &&
      *result.processed_end_time_seconds ==
          measurement.lidar_end_time_seconds) {
    state.propagation_completed_ = true;
    return ProcessAction::kRunDownstream;
  }

  state.fault_latched_ = true;
  return ProcessAction::kFaultLatched;
}

// Accepts engine initialization or a proof belonging to the submitted group.
ProcessAction coordinateMappingResult(
    EpochCoordinatorState& state,
    const core::MeasurementGroup& measurement,
    const core::MappingResult& result) {
  if (state.fault_latched_ ||
      !state.processor_received_group_ ||
      measurement.epoch_id != state.frontend_epoch_id_ ||
      result.status == core::MappingProcessStatus::kFault) {
    state.fault_latched_ = true;
    return ProcessAction::kFaultLatched;
  }
  if (result.status == core::MappingProcessStatus::kInitializing) {
    if (!state.propagation_completed_ &&
        !result.propagation.has_value() &&
        result.fault == core::MappingFaultReason::kNone) {
      return ProcessAction::kInitializingContinue;
    }
    state.fault_latched_ = true;
    return ProcessAction::kFaultLatched;
  }
  if (result.initialization_completed ||
      result.fault != core::MappingFaultReason::kNone ||
      !result.propagation.has_value()) {
    state.fault_latched_ = true;
    return ProcessAction::kFaultLatched;
  }

  const core::MappingPropagationProof& proof =
      *result.propagation;
  if (proof.epoch_id != measurement.epoch_id ||
      proof.lidar_begin_time_seconds !=
          measurement.lidar_begin_time_seconds ||
      proof.lidar_end_time_seconds !=
          measurement.lidar_end_time_seconds) {
    state.fault_latched_ = true;
    return ProcessAction::kFaultLatched;
  }

  state.propagation_completed_ = true;
  return ProcessAction::kRunDownstream;
}

}  // namespace ros1
}  // namespace fast_lio
