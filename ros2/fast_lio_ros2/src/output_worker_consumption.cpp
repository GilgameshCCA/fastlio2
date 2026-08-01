#include "output_worker.hpp"

#include <array>
#include <utility>
#include <variant>

#include "output_worker_internal.hpp"

namespace fast_lio {
namespace ros2 {
namespace {

// Creates one unordered lifecycle cause for a normally drained cancellation.
TerminationCause lifecycleCancellationCause(
    CancellationReason reason,
    std::optional<std::uint64_t> watermark) {
  return detail::unorderedSinkCause(
      reason == CancellationReason::kNodeRequested
          ? SinkStatus::kNodeRequestedCancellation
          : SinkStatus::kExternalContextCancellation,
      ConsumptionSource::kLifecycle,
      ConsumerFaultStage::kNone,
      watermark);
}

}  // namespace

// Processes one move-only ordered source and returns true when terminal.
bool OutputWorker::handleOrdered(
    OrderedChannelItem item,
    TerminalSnapshot& terminal) {
  if (std::holds_alternative<QueuedFrameResult>(item)) {
    return handleResult(
        std::get<QueuedFrameResult>(std::move(item)), terminal);
  }
  if (std::holds_alternative<QueuedControlEvent>(item)) {
    return handleControlEvent(
        std::get<QueuedControlEvent>(std::move(item)), terminal);
  }
  return handleAdapterFault(
      std::get<QueuedAdapterFault>(std::move(item)), terminal);
}

// Applies conversion and eleven frozen sinks to one retained result.
bool OutputWorker::handleResult(
    QueuedFrameResult result,
    TerminalSnapshot& terminal) {
  detail::resetCurrentConsumption(terminal);
  const ResultPreparation preparation = sink_->prepareResult(result);
  if (preparation.outcome.status != SinkStatus::kSuccess) {
    terminal.skipped_after_termination_mask = detail::kAllResultSinkMask;
    terminal.incomplete_sink_side_effect_possible =
        preparation.outcome.incomplete_side_effect_possible;
    terminal.primary_cause = detail::orderedSinkCause(
        preparation.outcome.status,
        ConsumptionSource::kResult,
        ConsumerFaultStage::kResultConversion,
        result.delivery_sequence);
    terminal.consumer_faulted =
        preparation.outcome.status == SinkStatus::kFailure;
    finish(std::move(terminal), true);
    return true;
  }

  const std::uint64_t enabled =
      preparation.enabled_sink_mask & detail::kAllResultSinkMask;
  for (std::size_t index = 0; index < 11U; ++index) {
    const std::uint64_t bit = std::uint64_t{1} << index;
    if ((enabled & bit) == 0U) {
      continue;
    }
    const auto sink = static_cast<ResultSink>(index);
    const SinkOutcome outcome = sink_->consumeResultSink(sink, result);
    if (outcome.status == SinkStatus::kSuccess) {
      terminal.completed_sink_mask |= bit;
      continue;
    }

    if (outcome.status == SinkStatus::kFailure) {
      terminal.failed_sink_mask = bit;
      terminal.consumer_faulted = true;
    } else {
      terminal.cancelled_sink_mask = bit;
    }
    terminal.skipped_after_termination_mask =
        detail::maskAfter(index, 11U);
    terminal.partial_output = terminal.completed_sink_mask != 0U;
    terminal.incomplete_sink_side_effect_possible =
        outcome.incomplete_side_effect_possible;
    terminal.primary_cause = detail::orderedSinkCause(
        outcome.status,
        ConsumptionSource::kResult,
        ConsumerFaultStage::kResultSink,
        result.delivery_sequence);
    terminal.primary_cause->result_sink = sink;
    finish(std::move(terminal), true);
    return true;
  }

  ++fully_consumed_count_;
  last_completed_sequence_ = result.delivery_sequence;
  return false;
}

// Applies the closed per-event sink sequence to one control event.
bool OutputWorker::handleControlEvent(
    QueuedControlEvent event,
    TerminalSnapshot& terminal) {
  detail::resetCurrentConsumption(terminal);
  std::array<ControlEventSink, 4> stages{};
  std::size_t stage_count = 0;
  bool terminal_source = false;
  if (std::holds_alternative<core::SessionStarted>(event.event)) {
    stages[0] = ControlEventSink::kSessionStateResetCommit;
    stages[1] = ControlEventSink::kSessionStartedLog;
    stage_count = 2;
  } else if (std::holds_alternative<core::SessionInterrupted>(event.event)) {
    stages = {
        ControlEventSink::kPcdSegmentFlush,
        ControlEventSink::kRuntimeFilesFlush,
        ControlEventSink::kSessionSummaryLog,
        ControlEventSink::kSessionStateCloseCommit};
    stage_count = 4;
  } else if (std::holds_alternative<
                 core::ImuInitializationCompleted>(event.event)) {
    stages[0] = ControlEventSink::kImuInitializationLog;
    stage_count = 1;
  } else {
    stages[0] = ControlEventSink::kTerminalFaultLog;
    stage_count = 1;
    terminal_source = true;
  }

  for (std::size_t index = 0; index < stage_count; ++index) {
    const std::uint64_t bit = std::uint64_t{1} << index;
    const SinkOutcome outcome =
        sink_->consumeControlEventSink(stages[index], event);
    if (outcome.status == SinkStatus::kSuccess) {
      terminal.completed_sink_mask |= bit;
      continue;
    }

    if (outcome.status == SinkStatus::kFailure) {
      terminal.failed_sink_mask = bit;
      terminal.consumer_faulted = true;
    } else {
      terminal.cancelled_sink_mask = bit;
    }
    terminal.skipped_after_termination_mask =
        detail::maskAfter(index, stage_count);
    terminal.partial_output = terminal.completed_sink_mask != 0U;
    terminal.incomplete_sink_side_effect_possible =
        outcome.incomplete_side_effect_possible;
    TerminationCause sink_cause = detail::orderedSinkCause(
        outcome.status,
        ConsumptionSource::kControlEvent,
        ConsumerFaultStage::kControlEventSink,
        event.delivery_sequence);
    sink_cause.event_sink = stages[index];
    if (terminal_source) {
      const auto& fault = std::get<core::TerminalFault>(event.event);
      terminal.primary_cause = TerminationCause{
          TerminationKind::kCoreTerminalFault,
          ConsumptionSource::kControlEvent,
          ConsumerFaultStage::kNone,
          event.delivery_sequence};
      terminal.primary_cause->core_fault_reason = fault.reason;
      addSecondaryCause(terminal, std::move(sink_cause));
    } else {
      terminal.primary_cause = std::move(sink_cause);
    }
    finish(std::move(terminal), true);
    return true;
  }

  if (terminal_source) {
    const auto& fault = std::get<core::TerminalFault>(event.event);
    terminal.primary_cause = TerminationCause{
        TerminationKind::kCoreTerminalFault,
        ConsumptionSource::kControlEvent,
        ConsumerFaultStage::kNone,
        event.delivery_sequence};
    terminal.primary_cause->core_fault_reason = fault.reason;
    terminal.current_item_fully_consumed = true;
    finish(std::move(terminal), true);
    return true;
  }

  ++fully_consumed_count_;
  last_completed_sequence_ = event.delivery_sequence;
  return false;
}

// Processes one producer fault as a terminal ordered source.
bool OutputWorker::handleAdapterFault(
    QueuedAdapterFault fault,
    TerminalSnapshot& terminal) {
  detail::resetCurrentConsumption(terminal);
  const SinkOutcome outcome = sink_->consumeAdapterFault(fault);
  terminal.primary_cause = TerminationCause{
      TerminationKind::kAdapterFault,
      ConsumptionSource::kProducerFault,
      ConsumerFaultStage::kNone,
      fault.delivery_sequence};
  terminal.primary_cause->adapter_fault_reason = fault.reason;
  terminal.primary_cause->adapter_fault_source = fault.source;
  if (outcome.status == SinkStatus::kSuccess) {
    terminal.completed_sink_mask = 1U;
    terminal.current_item_fully_consumed = true;
  } else {
    if (outcome.status == SinkStatus::kFailure) {
      terminal.failed_sink_mask = 1U;
      terminal.consumer_faulted = true;
    } else {
      terminal.cancelled_sink_mask = 1U;
    }
    terminal.incomplete_sink_side_effect_possible =
        outcome.incomplete_side_effect_possible;
    addSecondaryCause(
        terminal,
        detail::orderedSinkCause(
            outcome.status,
            ConsumptionSource::kProducerFault,
            ConsumerFaultStage::kProducerFaultSink,
            fault.delivery_sequence));
  }
  finish(std::move(terminal), true);
  return true;
}

// Processes one idle diagnostic snapshot or terminates on sink failure.
bool OutputWorker::handleDiagnostics(
    InputDiagnosticsSnapshot diagnostics,
    TerminalSnapshot& terminal) {
  detail::resetCurrentConsumption(terminal);
  const SinkOutcome outcome = sink_->consumeInputDiagnostics(diagnostics);
  if (outcome.status == SinkStatus::kSuccess) {
    return false;
  }
  terminal.primary_cause = detail::unorderedSinkCause(
      outcome.status,
      ConsumptionSource::kInputDiagnostics,
      ConsumerFaultStage::kInputDiagnosticsSink,
      last_completed_sequence_);
  terminal.consumer_faulted = outcome.status == SinkStatus::kFailure;
  if (outcome.status == SinkStatus::kFailure) {
    terminal.failed_sink_mask = 1U;
  } else {
    terminal.cancelled_sink_mask = 1U;
  }
  terminal.incomplete_sink_side_effect_possible =
      outcome.incomplete_side_effect_possible;
  finish(std::move(terminal), true);
  return true;
}

// Runs normal final sinks after a closed and drained channel.
void OutputWorker::handleLifecycle(TerminalSnapshot& terminal) {
  detail::resetCurrentConsumption(terminal);
  constexpr std::array<LifecycleSink, 3> stages = {
      LifecycleSink::kPcdFinalFlush,
      LifecycleSink::kRuntimeFilesFinalFlush,
      LifecycleSink::kShutdownLog};
  for (std::size_t index = 0; index < stages.size(); ++index) {
    const std::uint64_t bit = std::uint64_t{1} << index;
    const SinkOutcome outcome = sink_->consumeLifecycleSink(stages[index]);
    if (outcome.status == SinkStatus::kSuccess) {
      terminal.completed_sink_mask |= bit;
      continue;
    }
    if (outcome.status == SinkStatus::kFailure) {
      terminal.failed_sink_mask = bit;
      terminal.consumer_faulted = true;
    } else {
      terminal.cancelled_sink_mask = bit;
    }
    terminal.skipped_after_termination_mask =
        detail::maskAfter(index, stages.size());
    terminal.partial_output = terminal.completed_sink_mask != 0U;
    terminal.incomplete_sink_side_effect_possible =
        outcome.incomplete_side_effect_possible;
    terminal.primary_cause = detail::unorderedSinkCause(
        outcome.status,
        ConsumptionSource::kLifecycle,
        ConsumerFaultStage::kLifecycleSink,
        last_completed_sequence_);
    terminal.primary_cause->lifecycle_sink = stages[index];
    if (const auto reason = sink_->cancellationReason()) {
      addSecondaryCause(
          terminal,
          lifecycleCancellationCause(*reason, last_completed_sequence_));
    }
    finish(std::move(terminal), false);
    return;
  }
  terminal.current_item_fully_consumed = true;
  if (const auto reason = sink_->cancellationReason()) {
    terminal.primary_cause =
        lifecycleCancellationCause(*reason, last_completed_sequence_);
  }
  finish(std::move(terminal), false);
}

}  // namespace ros2
}  // namespace fast_lio
