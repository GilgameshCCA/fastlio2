#ifndef FAST_LIO_ROS2_OUTPUT_WORKER_TEST_SUPPORT_HPP
#define FAST_LIO_ROS2_OUTPUT_WORKER_TEST_SUPPORT_HPP

#include <array>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <optional>

#include "fast_lio/core/fast_lio_core.hpp"
#include "output_worker.hpp"

namespace fast_lio {
namespace ros2 {
namespace test {

inline constexpr auto kOutputWorkerTestTimeout = std::chrono::seconds(10);

/** Fixed test record types emitted by the scripted serial sink. */
enum class RecordKind {
  kResult,
  kEvent,
  kAdapterFault,
  kDiagnostics,
  kCancellation,
  kLifecycle,
};

/** One allocation-free sink call record. */
struct SinkRecord {
  RecordKind kind = RecordKind::kDiagnostics;
  std::uint64_t value = 0;
  std::uint64_t stage = 0;
};

/** Deterministic bounded sink with optional blocking and failure injection. */
class ScriptedSink final : public OutputSink {
 public:
  // Freezes one result sink failure before worker start.
  void failResultAt(ResultSink sink, bool incomplete = true);

  // Freezes side-effect-free result conversion failure before worker start.
  void failResultPreparation();

  // Freezes one result sink cancellation before worker start.
  void cancelResultAt(ResultSink sink, SinkStatus status);

  // Freezes one control-event sink failure before worker start.
  void failEventAt(ControlEventSink sink);

  // Freezes producer-fault log failure before worker start.
  void failAdapterFaultSink();

  // Blocks the first diagnostic call until releaseDiagnostic() is invoked.
  void blockFirstDiagnostic();

  // Freezes diagnostic sink failure before worker start.
  void failDiagnosticSink();

  // Freezes cancellation-log failure before worker start.
  void failCancellationSink();

  // Freezes one lifecycle sink failure before worker start.
  void failLifecycleAt(LifecycleSink sink);

  // Waits with a bound until the requested diagnostic call has entered.
  bool waitForDiagnosticCalls(std::size_t count);

  // Releases a blocked first diagnostic sink call.
  void releaseDiagnostic();

  // Returns one fixed record count after worker join.
  std::size_t recordCount() const;

  // Copies one fixed record after worker join.
  SinkRecord record(std::size_t index) const;

  // Enables frozen result sinks after side-effect-free conversion.
  ResultPreparation prepareResult(
      const QueuedFrameResult& result) noexcept override;

  // Records one result stage and injects its frozen disposition.
  SinkOutcome consumeResultSink(
      ResultSink sink,
      const QueuedFrameResult& result) noexcept override;

  // Records one event stage and injects its frozen disposition.
  SinkOutcome consumeControlEventSink(
      ControlEventSink sink,
      const QueuedControlEvent& event) noexcept override;

  // Records the immutable producer fault and returns its frozen outcome.
  SinkOutcome consumeAdapterFault(
      const QueuedAdapterFault& fault) noexcept override;

  // Records, optionally blocks, then returns the diagnostic disposition.
  SinkOutcome consumeInputDiagnostics(
      const InputDiagnosticsSnapshot& diagnostics) noexcept override;

  // Records the selected lifecycle cancellation and its frozen disposition.
  SinkOutcome consumeCancellation(
      CancellationReason reason) noexcept override;

  // Records one lifecycle stage and injects its frozen disposition.
  SinkOutcome consumeLifecycleSink(LifecycleSink sink) noexcept override;

 private:
  // Records one sink call under the internal test mutex.
  void recordCall(
      RecordKind kind,
      std::uint64_t value,
      std::uint64_t stage) noexcept;

  // Records one sink call while the caller already owns mutex_.
  void recordCallLocked(
      RecordKind kind,
      std::uint64_t value,
      std::uint64_t stage) noexcept;

  mutable std::mutex mutex_;
  std::condition_variable condition_;
  std::array<SinkRecord, 64> records_{};
  std::size_t record_count_ = 0;
  std::size_t diagnostic_calls_ = 0;
  std::optional<ResultSink> failing_result_sink_;
  std::optional<ControlEventSink> failing_event_sink_;
  std::optional<LifecycleSink> failing_lifecycle_sink_;
  SinkOutcome adapter_fault_outcome_{};
  SinkOutcome diagnostic_outcome_{};
  SinkOutcome cancellation_outcome_{};
  SinkOutcome result_sink_outcome_{};
  ResultPreparation result_preparation_{};
  bool block_first_diagnostic_ = false;
  bool diagnostic_released_ = false;
};

// Returns one public core configuration that can produce a result lease.
core::FastLioCoreConfig makeOutputWorkerCoreConfig();

// Obtains one real move-only lease through only the installed public core API.
core::FrameResultLease takePublicLease();

}  // namespace test
}  // namespace ros2
}  // namespace fast_lio

#endif  // FAST_LIO_ROS2_OUTPUT_WORKER_TEST_SUPPORT_HPP
