#ifndef FAST_LIO_ROS2_RUNTIME_LOGGER_TEST_SUPPORT_HPP
#define FAST_LIO_ROS2_RUNTIME_LOGGER_TEST_SUPPORT_HPP

#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <mutex>
#include <optional>
#include <vector>

#include "output_worker.hpp"
#include "runtime_logger.hpp"

namespace fast_lio {
namespace ros2 {
namespace test {

/** Deterministic record/failure boundary used only by logger tests. */
class RecordingLogSink final : public RuntimeLogSink {
 public:
  // Reserves bounded test storage before any noexcept emission.
  RecordingLogSink();

  // Fails the first matching reason and optionally blocks that attempt.
  void failAt(RuntimeLogReason reason, bool block = false);

  // Waits until at least the requested number of sink calls were attempted.
  bool waitForAttempts(std::size_t count);

  // Releases a matching blocked failing attempt.
  void releaseFailure();

  // Returns the number of attempted records.
  std::size_t attemptCount() const;

  // Copies one attempted bounded record.
  RuntimeLogRecord attempt(std::size_t index) const;

  // Records one attempt and applies the frozen failure once.
  bool emit(const RuntimeLogRecord& record) noexcept override;

 private:
  mutable std::mutex mutex_;
  std::condition_variable condition_;
  std::vector<RuntimeLogRecord> attempts_;
  std::optional<RuntimeLogReason> failing_reason_;
  bool block_failure_ = false;
  bool failure_released_ = false;
  bool failure_consumed_ = false;
};

/** Test-only OutputSink that routes every frozen log stage to RuntimeLogger. */
class RuntimeLoggingWorkerSink final : public OutputSink {
 public:
  // Borrows one deterministic log sink for the worker/logger lifetime.
  explicit RuntimeLoggingWorkerSink(RuntimeLogSink& sink) noexcept;

  // Enables only the frame-log bit for a retained result.
  ResultPreparation prepareResult(
      const QueuedFrameResult& result) noexcept override;

  // Routes the enabled frame-log bit through typed result observations.
  SinkOutcome consumeResultSink(
      ResultSink sink,
      const QueuedFrameResult& result) noexcept override;

  // Routes only the logging stage belonging to each typed control event.
  SinkOutcome consumeControlEventSink(
      ControlEventSink sink,
      const QueuedControlEvent& event) noexcept override;

  // Routes the typed first producer fault without changing its reason.
  SinkOutcome consumeAdapterFault(
      const QueuedAdapterFault& fault) noexcept override;

  // Routes one D5-29 snapshot through the logger's fixed delta mapping.
  SinkOutcome consumeInputDiagnostics(
      const InputDiagnosticsSnapshot& diagnostics) noexcept override;

  // Routes the selected cancellation through its output-thread log stage.
  SinkOutcome consumeCancellation(
      CancellationReason reason) noexcept override;

  // Routes only normal shutdown logging; final file stages are no-ops here.
  SinkOutcome consumeLifecycleSink(LifecycleSink sink) noexcept override;

 private:
  // Maps one logger boolean to the serial worker sink contract.
  static SinkOutcome outcome(bool success) noexcept;

  RuntimeLogger logger_;
  RuntimeLogger::TimePoint now_{};
};

}  // namespace test
}  // namespace ros2
}  // namespace fast_lio

#endif  // FAST_LIO_ROS2_RUNTIME_LOGGER_TEST_SUPPORT_HPP
