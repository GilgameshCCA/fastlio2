#include "runtime_logger_test_support.hpp"

#include <variant>

namespace fast_lio {
namespace ros2 {
namespace test {

// Reserves bounded test storage before any noexcept emission.
RecordingLogSink::RecordingLogSink() {
  attempts_.reserve(64U);
}

// Fails the first matching reason and optionally blocks that attempt.
void RecordingLogSink::failAt(RuntimeLogReason reason, bool block) {
  std::lock_guard<std::mutex> lock(mutex_);
  failing_reason_ = reason;
  block_failure_ = block;
}

// Waits until at least the requested number of sink calls were attempted.
bool RecordingLogSink::waitForAttempts(std::size_t count) {
  std::unique_lock<std::mutex> lock(mutex_);
  return condition_.wait_for(
      lock,
      std::chrono::seconds(10),
      [this, count] { return attempts_.size() >= count; });
}

// Releases a matching blocked failing attempt.
void RecordingLogSink::releaseFailure() {
  std::lock_guard<std::mutex> lock(mutex_);
  failure_released_ = true;
  condition_.notify_all();
}

// Returns the number of attempted records.
std::size_t RecordingLogSink::attemptCount() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return attempts_.size();
}

// Copies one attempted bounded record.
RuntimeLogRecord RecordingLogSink::attempt(std::size_t index) const {
  std::lock_guard<std::mutex> lock(mutex_);
  return attempts_.at(index);
}

// Records one attempt and applies the frozen failure once.
bool RecordingLogSink::emit(const RuntimeLogRecord& record) noexcept {
  try {
    std::unique_lock<std::mutex> lock(mutex_);
    attempts_.push_back(record);
    condition_.notify_all();
    const bool fail = failing_reason_ == record.descriptor.reason &&
        !failure_consumed_;
    if (!fail) {
      return true;
    }
    failure_consumed_ = true;
    if (block_failure_) {
      condition_.wait(lock, [this] { return failure_released_; });
    }
    return false;
  } catch (...) {
    return false;
  }
}

// Borrows one deterministic log sink for the worker/logger lifetime.
RuntimeLoggingWorkerSink::RuntimeLoggingWorkerSink(
    RuntimeLogSink& sink) noexcept
    : logger_(sink) {}

// Enables only the frame-log bit for a retained result.
ResultPreparation RuntimeLoggingWorkerSink::prepareResult(
    const QueuedFrameResult& result) noexcept {
  (void)result;
  return {{}, std::uint16_t{1U} << 10U};
}

// Routes the enabled frame-log bit through typed result observations.
SinkOutcome RuntimeLoggingWorkerSink::consumeResultSink(
    ResultSink sink,
    const QueuedFrameResult& result) noexcept {
  if (sink != ResultSink::kFrameLog || !result.lease) {
    return {SinkStatus::kFailure, false};
  }
  FrameLogCounters counters;
  counters.delivery_sequence = result.delivery_sequence;
  return outcome(logger_.consumeFrame(*result.lease, counters, now_));
}

// Routes only the logging stage belonging to each typed control event.
SinkOutcome RuntimeLoggingWorkerSink::consumeControlEventSink(
    ControlEventSink sink,
    const QueuedControlEvent& event) noexcept {
  switch (sink) {
    case ControlEventSink::kSessionStartedLog:
      return outcome(logger_.consumeSessionStarted(
          std::get<core::SessionStarted>(event.event)));
    case ControlEventSink::kSessionSummaryLog:
      return outcome(logger_.consumeSessionInterrupted(
          std::get<core::SessionInterrupted>(event.event)));
    case ControlEventSink::kImuInitializationLog:
      return outcome(logger_.consumeImuInitialization(
          std::get<core::ImuInitializationCompleted>(event.event)));
    case ControlEventSink::kTerminalFaultLog:
      return outcome(logger_.consumeTerminalFault(
          std::get<core::TerminalFault>(event.event)));
    case ControlEventSink::kSessionStateResetCommit:
    case ControlEventSink::kPcdSegmentFlush:
    case ControlEventSink::kRuntimeFilesFlush:
    case ControlEventSink::kSessionStateCloseCommit:
      return {};
  }
  return {SinkStatus::kFailure, false};
}

// Routes the typed first producer fault without changing its reason.
SinkOutcome RuntimeLoggingWorkerSink::consumeAdapterFault(
    const QueuedAdapterFault& fault) noexcept {
  return outcome(logger_.consumeAdapterFault(fault));
}

// Routes one D5-29 snapshot through the logger's fixed delta mapping.
SinkOutcome RuntimeLoggingWorkerSink::consumeInputDiagnostics(
    const InputDiagnosticsSnapshot& diagnostics) noexcept {
  return outcome(logger_.consumeDiagnostics(diagnostics, now_));
}

// Routes the selected cancellation through its output-thread log stage.
SinkOutcome RuntimeLoggingWorkerSink::consumeCancellation(
    CancellationReason reason) noexcept {
  return outcome(logger_.consumeCancellation(reason));
}

// Routes only normal shutdown logging; final file stages are no-ops here.
SinkOutcome RuntimeLoggingWorkerSink::consumeLifecycleSink(
    LifecycleSink sink) noexcept {
  if (sink == LifecycleSink::kShutdownLog) {
    return outcome(logger_.consumeShutdownComplete());
  }
  return {};
}

// Maps one logger boolean to the serial worker sink contract.
SinkOutcome RuntimeLoggingWorkerSink::outcome(bool success) noexcept {
  return success ? SinkOutcome{} : SinkOutcome{SinkStatus::kFailure, true};
}

}  // namespace test
}  // namespace ros2
}  // namespace fast_lio
