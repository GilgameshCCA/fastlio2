#include "production_output_sink.hpp"

#include <chrono>
#include <stdexcept>
#include <utility>
#include <variant>

namespace fast_lio {
namespace ros2 {
namespace {

// Returns one checked logger reference before RuntimeLogger construction.
RuntimeLogSink& requireLogSink(
    const std::shared_ptr<RuntimeLogSink>& sink) {
  if (!sink) {
    throw std::invalid_argument("production log sink is required");
  }
  return *sink;
}

}  // namespace

// Takes runtime output and borrows fixed serial publication/logging sources.
ProductionOutputSink::ProductionOutputSink(
    std::unique_ptr<RuntimeOutput> runtime_output,
    ResultMessageSelection selection,
    std::shared_ptr<RosOutputPublisher> publisher,
    std::shared_ptr<RuntimeLogSink> log_sink,
    core::FastLioCore& core,
    std::shared_ptr<OutputChannel> channel)
    : runtime_output_(std::move(runtime_output)),
      selection_(selection),
      publisher_(std::move(publisher)),
      log_sink_(std::move(log_sink)),
      logger_(requireLogSink(log_sink_)),
      core_(core),
      channel_(std::move(channel)) {
  if (!runtime_output_ || !publisher_ || !channel_) {
    throw std::invalid_argument("production output dependencies are required");
  }
}

// Completes pure message/row conversion and freezes enabled result bits.
ResultPreparation ProductionOutputSink::prepareResult(
    const QueuedFrameResult& result) noexcept {
  prepared_messages_.reset();
  if (!result.lease) {
    const bool logged = logger_.consumeRuntimeSinkFailure(100U);
    return {{SinkStatus::kFailure, !logged}, 0U};
  }
  try {
    FrameMessageConversion conversion =
        convertFrameResultMessages(*result.lease, selection_);
    if (!conversion.value) {
      const bool logged = logger_.consumeRuntimeSinkFailure(
          101U + static_cast<std::uint64_t>(conversion.status));
      return {{SinkStatus::kFailure, !logged}, 0U};
    }
    const RuntimeOutputStatus status = runtime_output_->prepareResult(
        *result.lease, *conversion.value, result.delivery_sequence);
    if (status != RuntimeOutputStatus::kSuccess) {
      return {runtimeOutcome(status, 105U, false), 0U};
    }
    prepared_messages_ = std::move(*conversion.value);
    return {{}, runtime_output_->preparedResult().enabled_sink_mask};
  } catch (...) {
    const bool logged = logger_.consumeRuntimeSinkFailure(106U);
    return {{SinkStatus::kFailure, !logged}, 0U};
  }
}

// Executes one frozen result publication/file/log stage.
SinkOutcome ProductionOutputSink::consumeResultSink(
    ResultSink sink,
    const QueuedFrameResult& result) noexcept {
  if (!prepared_messages_ || !result.lease) {
    const bool logged = logger_.consumeRuntimeSinkFailure(110U);
    return {SinkStatus::kFailure, !logged};
  }
  try {
    switch (sink) {
      case ResultSink::kOdometryPublish: {
        SinkOutcome published = publicationOutcome(
            publisher_->publishOdometry(prepared_messages_->odometry), 0U);
        if (published.status != SinkStatus::kSuccess) {
          return published;
        }
        return runtimeOutcome(
            runtime_output_->commitRetainedResult(), 0U, false, true);
      }
      case ResultSink::kTfPublish:
        return publicationOutcome(
            publisher_->publishTransform(prepared_messages_->transform), 1U);
      case ResultSink::kCloudRegisteredPublish:
        if (!prepared_messages_->registered_cloud) {
          return {SinkStatus::kFailure, false};
        }
        return publicationOutcome(
            publisher_->publishRegisteredCloud(
                *prepared_messages_->registered_cloud),
            2U);
      case ResultSink::kCloudRegisteredBodyPublish:
        if (!prepared_messages_->body_cloud) {
          return {SinkStatus::kFailure, false};
        }
        return publicationOutcome(
            publisher_->publishBodyCloud(*prepared_messages_->body_cloud),
            3U);
      case ResultSink::kPathPublishCommit: {
        const auto& path = runtime_output_->preparedResult().path;
        if (!path) {
          return {SinkStatus::kFailure, false};
        }
        SinkOutcome published =
            publicationOutcome(publisher_->publishPath(*path), 4U);
        if (published.status != SinkStatus::kSuccess) {
          return published;
        }
        return runtimeOutcome(
            runtime_output_->commitPath(), 4U, false, true);
      }
      case ResultSink::kPcdAppendOrSegmentWriteCommit: {
        const std::uint64_t previous =
            runtime_output_->snapshot().pcd_written_segment_count;
        const RuntimeOutputStatus status =
            runtime_output_->appendPcd(*result.lease);
        if (status != RuntimeOutputStatus::kSuccess) {
          return runtimeOutcome(status, 5U, true);
        }
        return logNewPcdSegments(previous);
      }
      case ResultSink::kPreStateWrite:
        return runtimeOutcome(
            runtime_output_->writePreState(), 6U, false);
      case ResultSink::kPostStateWrite:
        return runtimeOutcome(
            runtime_output_->writePostState(), 7U, false);
      case ResultSink::kPositionWrite:
        return runtimeOutcome(
            runtime_output_->writePosition(), 8U, false);
      case ResultSink::kTimingWrite:
        return runtimeOutcome(
            runtime_output_->writeTiming(), 9U, false);
      case ResultSink::kFrameLog: {
        FrameLogCounters counters;
        const core::CoreState core_state = core_.state();
        counters.core_outputs = core_state.outputs;
        counters.map_memory = core_state.map_memory;
        counters.result_queue = channel_->resultSnapshot();
        counters.delivery_sequence = result.delivery_sequence;
        return loggerOutcome(logger_.consumeFrame(
            *result.lease, counters, RuntimeLogger::Clock::now()));
      }
    }
  } catch (...) {
    logger_.consumeRuntimeSinkFailure(
        120U + static_cast<std::uint64_t>(sink));
    return {SinkStatus::kFailure, true};
  }
  return {SinkStatus::kFailure, false};
}

// Executes one closed session/initialization/terminal event stage.
SinkOutcome ProductionOutputSink::consumeControlEventSink(
    ControlEventSink sink,
    const QueuedControlEvent& event) noexcept {
  try {
    switch (sink) {
      case ControlEventSink::kSessionStateResetCommit:
        return runtimeOutcome(
            runtime_output_->resetSession(
                std::get<core::SessionStarted>(event.event).session_id),
            20U, false);
      case ControlEventSink::kSessionStartedLog:
        return loggerOutcome(logger_.consumeSessionStarted(
            std::get<core::SessionStarted>(event.event)));
      case ControlEventSink::kPcdSegmentFlush: {
        const std::uint64_t previous =
            runtime_output_->snapshot().pcd_written_segment_count;
        const RuntimeOutputStatus status =
            runtime_output_->flushPcdSegment();
        if (status != RuntimeOutputStatus::kSuccess) {
          return runtimeOutcome(status, 22U, true);
        }
        return logNewPcdSegments(previous);
      }
      case ControlEventSink::kRuntimeFilesFlush:
        return runtimeOutcome(
            runtime_output_->flushRuntimeFiles(), 23U, false);
      case ControlEventSink::kSessionSummaryLog:
        return loggerOutcome(logger_.consumeSessionInterrupted(
            std::get<core::SessionInterrupted>(event.event)));
      case ControlEventSink::kSessionStateCloseCommit:
        return runtimeOutcome(
            runtime_output_->closeSession(
                std::get<core::SessionInterrupted>(event.event)
                    .old_session_id),
            25U, false);
      case ControlEventSink::kImuInitializationLog:
        return loggerOutcome(logger_.consumeImuInitialization(
            std::get<core::ImuInitializationCompleted>(event.event)));
      case ControlEventSink::kTerminalFaultLog:
        return loggerOutcome(logger_.consumeTerminalFault(
            std::get<core::TerminalFault>(event.event)));
    }
  } catch (...) {
    logger_.consumeRuntimeSinkFailure(
        130U + static_cast<std::uint64_t>(sink));
    return {SinkStatus::kFailure, true};
  }
  return {SinkStatus::kFailure, false};
}

// Logs the typed first producer fault without changing its primary reason.
SinkOutcome ProductionOutputSink::consumeAdapterFault(
    const QueuedAdapterFault& fault) noexcept {
  return loggerOutcome(logger_.consumeAdapterFault(fault));
}

// Logs one idle merged input diagnostic snapshot.
SinkOutcome ProductionOutputSink::consumeInputDiagnostics(
    const InputDiagnosticsSnapshot& diagnostics) noexcept {
  return loggerOutcome(logger_.consumeDiagnostics(
      diagnostics, RuntimeLogger::Clock::now()));
}

// Logs one already selected output-thread cancellation.
SinkOutcome ProductionOutputSink::consumeCancellation(
    CancellationReason reason) noexcept {
  return loggerOutcome(logger_.consumeCancellation(reason));
}

// Reports the node latch or invalid context after normal final sinks run.
std::optional<CancellationReason>
ProductionOutputSink::cancellationReason() const noexcept {
  return publisher_->cancellationReason();
}

// Executes checked final PCD/file flushes and shutdown logging.
SinkOutcome ProductionOutputSink::consumeLifecycleSink(
    LifecycleSink sink) noexcept {
  try {
    switch (sink) {
      case LifecycleSink::kPcdFinalFlush: {
        const std::uint64_t previous =
            runtime_output_->snapshot().pcd_written_segment_count;
        const RuntimeOutputStatus status =
            runtime_output_->flushPcdSegment();
        if (status != RuntimeOutputStatus::kSuccess) {
          return runtimeOutcome(status, 30U, true);
        }
        return logNewPcdSegments(previous);
      }
      case LifecycleSink::kRuntimeFilesFinalFlush:
        return runtimeOutcome(
            runtime_output_->flushRuntimeFiles(), 31U, false);
      case LifecycleSink::kShutdownLog:
        if (const auto reason = publisher_->cancellationReason()) {
          if (!logger_.consumeCancellation(*reason)) {
            return {SinkStatus::kFailure, true};
          }
        }
        return loggerOutcome(logger_.consumeShutdownComplete());
    }
  } catch (...) {
    logger_.consumeRuntimeSinkFailure(
        140U + static_cast<std::uint64_t>(sink));
    return {SinkStatus::kFailure, true};
  }
  return {SinkStatus::kFailure, false};
}

// Copies bounded runtime counters after the worker is joined.
RuntimeOutputSnapshot ProductionOutputSink::runtimeSnapshot() const noexcept {
  return runtime_output_->snapshot();
}

// Conservatively marks a failed logger call as a possible partial effect.
SinkOutcome ProductionOutputSink::loggerOutcome(bool success) noexcept {
  return success ? SinkOutcome{} : SinkOutcome{SinkStatus::kFailure, true};
}

// Maps runtime status and emits its frozen terminal error at most once.
SinkOutcome ProductionOutputSink::runtimeOutcome(
    RuntimeOutputStatus status,
    std::uint64_t stage_code,
    bool pcd_stage,
    bool earlier_external_effect) noexcept {
  if (status == RuntimeOutputStatus::kSuccess) {
    return {};
  }
  const bool logged = pcd_stage
      ? logger_.consumePcdFailure(status)
      : logger_.consumeRuntimeSinkFailure(stage_code);
  const bool incomplete = earlier_external_effect ||
      status == RuntimeOutputStatus::kFileWriteFailed ||
      status == RuntimeOutputStatus::kFileFlushFailed ||
      status == RuntimeOutputStatus::kPcdWriteFailed || !logged;
  return {SinkStatus::kFailure, incomplete};
}

// Preserves cancellation or reports/logs one context-valid publish failure.
SinkOutcome ProductionOutputSink::publicationOutcome(
    SinkOutcome outcome,
    std::uint64_t stage_code) noexcept {
  if (outcome.status == SinkStatus::kFailure) {
    if (!logger_.consumeRuntimeSinkFailure(stage_code)) {
      outcome.incomplete_side_effect_possible = true;
    }
  }
  return outcome;
}

// Logs each newly committed PCD segment after its write and flush succeed.
SinkOutcome ProductionOutputSink::logNewPcdSegments(
    std::uint64_t previous_segment_count) noexcept {
  const std::uint64_t current =
      runtime_output_->snapshot().pcd_written_segment_count;
  for (std::uint64_t index = previous_segment_count + 1U;
       index <= current;
       ++index) {
    if (!logger_.consumePcdSegmentSaved(index)) {
      return {SinkStatus::kFailure, true};
    }
  }
  return {};
}

}  // namespace ros2
}  // namespace fast_lio
