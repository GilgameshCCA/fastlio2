#include "output_worker_test_support.hpp"

#include <stdexcept>
#include <utility>

namespace fast_lio {
namespace ros2 {
namespace test {
namespace {

// Returns one fixed plane frame that reaches the public result callback.
core::Mid360Frame makeFrame(double timestamp_seconds) {
  core::Mid360Frame frame;
  frame.timestamp_seconds = timestamp_seconds;
  frame.points.push_back({});
  for (int x = -1; x <= 1; ++x) {
    for (int y = -1; y <= 1; ++y) {
      frame.points.push_back(core::Mid360Point{
          static_cast<float>(x),
          static_cast<float>(y),
          1.0F,
          static_cast<std::uint8_t>((x + 1) * 3 + y + 2),
          0x10,
          0,
          0});
    }
  }
  return frame;
}

// Returns one finite native-unit public IMU sample.
core::ImuSample makeImu(double timestamp_seconds) {
  return {timestamp_seconds, {0.0, 0.0, 1.0}, {0.0, 0.0, 0.0}};
}

}  // namespace

// Freezes one result sink failure before worker start.
void ScriptedSink::failResultAt(ResultSink sink, bool incomplete) {
  failing_result_sink_ = sink;
  result_sink_outcome_ = {SinkStatus::kFailure, incomplete};
}

// Freezes side-effect-free result conversion failure before worker start.
void ScriptedSink::failResultPreparation() {
  result_preparation_.outcome = {SinkStatus::kFailure, false};
}

// Freezes one result sink cancellation before worker start.
void ScriptedSink::cancelResultAt(ResultSink sink, SinkStatus status) {
  failing_result_sink_ = sink;
  result_sink_outcome_ = {status, true};
}

// Freezes one control-event sink failure before worker start.
void ScriptedSink::failEventAt(ControlEventSink sink) {
  failing_event_sink_ = sink;
}

// Freezes producer-fault log failure before worker start.
void ScriptedSink::failAdapterFaultSink() {
  adapter_fault_outcome_ = {SinkStatus::kFailure, false};
}

// Blocks the first diagnostic call until releaseDiagnostic() is invoked.
void ScriptedSink::blockFirstDiagnostic() {
  block_first_diagnostic_ = true;
}

// Freezes diagnostic sink failure before worker start.
void ScriptedSink::failDiagnosticSink() {
  diagnostic_outcome_ = {SinkStatus::kFailure, false};
}

// Freezes cancellation-log failure before worker start.
void ScriptedSink::failCancellationSink() {
  cancellation_outcome_ = {SinkStatus::kFailure, false};
}

// Freezes one lifecycle sink failure before worker start.
void ScriptedSink::failLifecycleAt(LifecycleSink sink) {
  failing_lifecycle_sink_ = sink;
}

// Waits with a bound until the requested diagnostic call has entered.
bool ScriptedSink::waitForDiagnosticCalls(std::size_t count) {
  std::unique_lock<std::mutex> lock(mutex_);
  return condition_.wait_for(
      lock,
      kOutputWorkerTestTimeout,
      [this, count] { return diagnostic_calls_ >= count; });
}

// Releases a blocked first diagnostic sink call.
void ScriptedSink::releaseDiagnostic() {
  std::lock_guard<std::mutex> lock(mutex_);
  diagnostic_released_ = true;
  condition_.notify_all();
}

// Returns one fixed record count after worker join.
std::size_t ScriptedSink::recordCount() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return record_count_;
}

// Copies one fixed record after worker join.
SinkRecord ScriptedSink::record(std::size_t index) const {
  std::lock_guard<std::mutex> lock(mutex_);
  return records_.at(index);
}

// Enables frozen result sinks after side-effect-free conversion.
ResultPreparation ScriptedSink::prepareResult(
    const QueuedFrameResult& result) noexcept {
  recordCall(RecordKind::kResult, result.delivery_sequence, 100U);
  return result_preparation_;
}

// Records one result stage and injects its frozen disposition.
SinkOutcome ScriptedSink::consumeResultSink(
    ResultSink sink,
    const QueuedFrameResult& result) noexcept {
  recordCall(
      RecordKind::kResult,
      result.delivery_sequence,
      static_cast<std::uint64_t>(sink));
  return failing_result_sink_ == sink ? result_sink_outcome_ : SinkOutcome{};
}

// Records one event stage and injects its frozen disposition.
SinkOutcome ScriptedSink::consumeControlEventSink(
    ControlEventSink sink,
    const QueuedControlEvent& event) noexcept {
  recordCall(
      RecordKind::kEvent,
      event.delivery_sequence,
      static_cast<std::uint64_t>(sink));
  if (failing_event_sink_ == sink) {
    return {SinkStatus::kFailure, false};
  }
  return {};
}

// Records the immutable producer fault and returns its frozen outcome.
SinkOutcome ScriptedSink::consumeAdapterFault(
    const QueuedAdapterFault& fault) noexcept {
  recordCall(
      RecordKind::kAdapterFault,
      fault.delivery_sequence,
      static_cast<std::uint64_t>(fault.reason));
  return adapter_fault_outcome_;
}

// Records, optionally blocks, then returns the diagnostic disposition.
SinkOutcome ScriptedSink::consumeInputDiagnostics(
    const InputDiagnosticsSnapshot& diagnostics) noexcept {
  std::unique_lock<std::mutex> lock(mutex_);
  recordCallLocked(
      RecordKind::kDiagnostics,
      diagnostics.snapshot_generation,
      0U);
  ++diagnostic_calls_;
  condition_.notify_all();
  if (block_first_diagnostic_ && diagnostic_calls_ == 1U) {
    condition_.wait(lock, [this] { return diagnostic_released_; });
  }
  return diagnostic_outcome_;
}

// Records the selected lifecycle cancellation and its frozen disposition.
SinkOutcome ScriptedSink::consumeCancellation(
    CancellationReason reason) noexcept {
  recordCall(
      RecordKind::kCancellation,
      static_cast<std::uint64_t>(reason),
      0U);
  return cancellation_outcome_;
}

// Records one lifecycle stage and injects its frozen disposition.
SinkOutcome ScriptedSink::consumeLifecycleSink(
    LifecycleSink sink) noexcept {
  recordCall(
      RecordKind::kLifecycle,
      0U,
      static_cast<std::uint64_t>(sink));
  if (failing_lifecycle_sink_ == sink) {
    return {SinkStatus::kFailure, true};
  }
  return {};
}

// Records one sink call under the internal test mutex.
void ScriptedSink::recordCall(
    RecordKind kind,
    std::uint64_t value,
    std::uint64_t stage) noexcept {
  std::lock_guard<std::mutex> lock(mutex_);
  recordCallLocked(kind, value, stage);
}

// Records one sink call while the caller already owns mutex_.
void ScriptedSink::recordCallLocked(
    RecordKind kind,
    std::uint64_t value,
    std::uint64_t stage) noexcept {
  if (record_count_ < records_.size()) {
    records_[record_count_] = {kind, value, stage};
    ++record_count_;
  }
}

// Returns one public core configuration that can produce a result lease.
core::FastLioCoreConfig makeOutputWorkerCoreConfig() {
  core::FastLioCoreConfig config;
  config.frontend.preprocessing = {false, 4, 0.01, 1};
  config.mapping.scan_voxel_leaf_size = 0.25;
  config.outputs.downsampled_world = true;
  config.result_queue_capacity = OutputChannel::kResultCapacity;
  return config;
}

// Obtains one real move-only lease through only the installed public core API.
core::FrameResultLease takePublicLease() {
  core::FastLioCore core(makeOutputWorkerCoreConfig());
  std::mutex mutex;
  std::condition_variable condition;
  std::optional<core::FrameResultLease> collected;
  const bool callbacks_registered = core.setResultCallback(
      [&mutex, &condition, &collected](core::FrameResultLease&& lease) {
        std::lock_guard<std::mutex> lock(mutex);
        if (!collected) {
          collected.emplace(std::move(lease));
          condition.notify_all();
        }
      }) && core.setEventCallback([](const auto&) {});
  if (!callbacks_registered ||
      core.start().status != core::StartStatus::kSuccess) {
    throw std::runtime_error("public lease source did not start");
  }

  for (std::size_t index = 0; index < 16U; ++index) {
    const double timestamp = static_cast<double>(index) * 0.01;
    if (core.pushLidar(makeFrame(timestamp)).status !=
            core::InputStatus::kAccepted ||
        core.pushImu(makeImu(timestamp)).status !=
            core::InputStatus::kAccepted) {
      core.stop();
      throw std::runtime_error("public lease source input was rejected");
    }
  }
  std::unique_lock<std::mutex> lock(mutex);
  if (!condition.wait_for(
          lock,
          kOutputWorkerTestTimeout,
          [&collected] { return collected.has_value(); })) {
    lock.unlock();
    core.stop();
    throw std::runtime_error("public lease source timed out");
  }
  core::FrameResultLease lease = std::move(*collected);
  lock.unlock();
  core.stop();
  return lease;
}

}  // namespace test
}  // namespace ros2
}  // namespace fast_lio
