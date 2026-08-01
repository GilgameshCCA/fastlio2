#include "runtime_logger.hpp"

#include "runtime_output.hpp"

namespace fast_lio {
namespace ros2 {
namespace {

// Builds a bounded record for one control/runtime/lifecycle observation.
RuntimeLogRecord makeEventRecord(
    RuntimeLogReason reason,
    std::uint64_t code = 0,
    std::uint64_t value = 0,
    std::uint64_t related_value = 0) {
  return {
      runtimeLogDescriptor(reason), RuntimeLogSubject::kNone,
      {code, value, related_value, 0, 0, 0}, {}};
}

}  // namespace

// Starts one session and resets only manifest-declared session state.
bool RuntimeLogger::consumeSessionStarted(
    const core::SessionStarted& event) noexcept {
  if (event.session_id == active_session_id_) {
    return !sink_failed_;
  }
  active_session_id_ = event.session_id;
  resetSessionState();
  return emit(makeEventRecord(
      RuntimeLogReason::kSessionStarted, 0, event.session_id));
}

// Logs one cold interruption and the flushed old-session summary.
bool RuntimeLogger::consumeSessionInterrupted(
    const core::SessionInterrupted& event) noexcept {
  if (!emit(makeEventRecord(
          RuntimeLogReason::kSessionInterrupted,
          static_cast<std::uint64_t>(event.reason),
          event.old_session_id,
          event.new_session_id))) {
    return false;
  }
  if (!session_summary_emitted_) {
    session_summary_emitted_ = true;
    if (!emit(makeEventRecord(
            RuntimeLogReason::kSessionSummary, 0, event.old_session_id))) {
      return false;
    }
  }
  active_session_id_ = 0;
  return true;
}

// Logs initialization at most once for the active session.
bool RuntimeLogger::consumeImuInitialization(
    const core::ImuInitializationCompleted& event) noexcept {
  if (imu_initialized_emitted_) {
    return !sink_failed_;
  }
  imu_initialized_emitted_ = true;
  return emit(makeEventRecord(
      RuntimeLogReason::kImuInitializationCompleted, 0, event.session_id));
}

// Logs a terminal core event without replacing its typed reason.
bool RuntimeLogger::consumeTerminalFault(
    const core::TerminalFault& event) noexcept {
  if (core_fault_emitted_) {
    return !sink_failed_;
  }
  core_fault_emitted_ = true;
  return emit(makeEventRecord(
      RuntimeLogReason::kCoreTerminalFault,
      static_cast<std::uint64_t>(event.reason), event.session_id));
}

// Logs the first typed producer fault with its original reason and source.
bool RuntimeLogger::consumeAdapterFault(
    const QueuedAdapterFault& fault) noexcept {
  if (adapter_fault_emitted_) {
    return !sink_failed_;
  }
  adapter_fault_emitted_ = true;
  const RuntimeLogReason reason =
      fault.reason == AdapterFaultReason::kEventFifoOverflow
      ? RuntimeLogReason::kEventFifoOverflow
      : RuntimeLogReason::kAdapterFault;
  return emit(makeEventRecord(
      reason,
      static_cast<std::uint64_t>(fault.reason),
      fault.delivery_sequence,
      static_cast<std::uint64_t>(fault.source)));
}

// Logs one node-requested or external-context cancellation observation.
bool RuntimeLogger::consumeCancellation(CancellationReason reason) noexcept {
  if (cancellation_emitted_) {
    return !sink_failed_;
  }
  cancellation_emitted_ = true;
  const RuntimeLogReason log_reason =
      reason == CancellationReason::kNodeRequested
      ? RuntimeLogReason::kNodeRequestedShutdown
      : RuntimeLogReason::kExternalContextShutdown;
  return emit(makeEventRecord(log_reason));
}

// Logs one successfully written and flushed nonempty PCD segment.
bool RuntimeLogger::consumePcdSegmentSaved(
    std::uint64_t segment_index) noexcept {
  return emit(makeEventRecord(
      RuntimeLogReason::kPcdSegmentSaved, 0, segment_index));
}

// Logs the exact terminal PCD status without retrying the PCD operation.
bool RuntimeLogger::consumePcdFailure(RuntimeOutputStatus status) noexcept {
  if (terminal_error_emitted_) {
    return !sink_failed_;
  }
  terminal_error_emitted_ = true;
  const RuntimeLogReason reason =
      status == RuntimeOutputStatus::kPcdFramePointLimit
      ? RuntimeLogReason::kPcdFramePointLimit
      : RuntimeLogReason::kPcdWriteFailed;
  return emit(makeEventRecord(reason, static_cast<std::uint64_t>(status)));
}

// Logs a non-PCD terminal sink failure unless this logger already failed.
bool RuntimeLogger::consumeRuntimeSinkFailure(
    std::uint64_t stage_code) noexcept {
  if (terminal_error_emitted_ || sink_failed_) {
    return !sink_failed_;
  }
  terminal_error_emitted_ = true;
  return emit(makeEventRecord(
      RuntimeLogReason::kRuntimeSinkFailed, stage_code));
}

// Logs any active-session summary followed by normal shutdown completion.
bool RuntimeLogger::consumeShutdownComplete() noexcept {
  if (shutdown_emitted_) {
    return !sink_failed_;
  }
  shutdown_emitted_ = true;
  if (active_session_id_ != 0U && !session_summary_emitted_) {
    session_summary_emitted_ = true;
    if (!emit(makeEventRecord(
            RuntimeLogReason::kSessionSummary, 0, active_session_id_))) {
      return false;
    }
  }
  return emit(makeEventRecord(RuntimeLogReason::kShutdownComplete));
}

}  // namespace ros2
}  // namespace fast_lio
