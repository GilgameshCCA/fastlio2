#ifndef FAST_LIO_ROS2_RUNTIME_LOGGER_HPP
#define FAST_LIO_ROS2_RUNTIME_LOGGER_HPP

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>

#include "fast_lio/core/fast_lio_core.hpp"
#include "output_channel_types.hpp"

namespace fast_lio {
namespace ros2 {

enum class RuntimeOutputStatus;

/**
 * Closed output-thread logging contract frozen by logging_manifest.json.
 *
 * RuntimeLogger accepts only typed core, channel, runtime-output, and lifecycle
 * observations. It owns fixed once/throttle state and calls one narrow sink;
 * for example, consumeDiagnostics() turns cumulative input counters into the
 * manifest's sensor-keyed warnings. A sink failure permanently faults this
 * logger, so callers must return that one failure to OutputWorker without a
 * retry or recursive runtime_sink_failed attempt.
 *
 * This module owns no thread, ROS node, queue, core, file, or diagnostic
 * counter. Callers must not invoke it from producer callbacks, infer state from
 * rendered text, add ad-hoc reasons, or share one instance across consumers.
 */

/** Frozen severity values used by every runtime log record. */
enum class RuntimeLogLevel : std::uint8_t {
  kDebug,
  kInfo,
  kWarn,
  kError,
  kFatal,
};

/** Exact 29-reason manifest order after removing unreachable diagnostics. */
enum class RuntimeLogReason : std::uint8_t {
  kConfigurationInvalid,
  kPcdIntervalOutOfRange,
  kOutputDirectoryFailed,
  kCoreStartFailed,
  kStartupComplete,
  kDdsLossUnknown,
  kInputAdapterRejected,
  kCoreInputNotAccepted,
  kInputReasonOverwritten,
  kResultPoolExhausted,
  kCallerResultDropped,
  kOutputQueueAtCapacity,
  kSessionStarted,
  kSessionInterrupted,
  kImuInitializationCompleted,
  kNoEffectivePoints,
  kFrameTimingQuality,
  kMapStatistics,
  kPcdSegmentSaved,
  kPcdFramePointLimit,
  kPcdWriteFailed,
  kRuntimeSinkFailed,
  kEventFifoOverflow,
  kAdapterFault,
  kCoreTerminalFault,
  kSessionSummary,
  kNodeRequestedShutdown,
  kExternalContextShutdown,
  kShutdownComplete,
};

/** Closed subjects used instead of parsing rendered log strings. */
enum class RuntimeLogSubject : std::uint8_t {
  kNone,
  kLidar,
  kImu,
};

/** Stable reason token and level pair copied from the manifest. */
struct RuntimeLogDescriptor {
  RuntimeLogReason reason = RuntimeLogReason::kConfigurationInvalid;
  const char* token = "configuration_invalid";
  RuntimeLogLevel level = RuntimeLogLevel::kFatal;
};

/** One bounded structured record rendered only by the configured log sink. */
struct RuntimeLogRecord {
  RuntimeLogDescriptor descriptor;
  RuntimeLogSubject subject = RuntimeLogSubject::kNone;
  std::array<std::uint64_t, 6> values{};
  std::array<double, 6> metrics{};
};

/** Narrow nonthrowing I/O boundary used by production and deterministic tests. */
class RuntimeLogSink {
 public:
  // Allows destruction through an injected logging boundary.
  virtual ~RuntimeLogSink() = default;

  // Emits one record once or reports the terminal sink failure.
  virtual bool emit(const RuntimeLogRecord& record) noexcept = 0;
};

/** Construction-thread failures allowed before the output worker exists. */
enum class ConstructionLogFailure : std::uint8_t {
  kConfigurationInvalid,
  kPcdIntervalOutOfRange,
  kOutputDirectoryFailed,
  kCoreStartFailed,
};

/**
 * Core/channel cumulative observations sampled at the frame-log sink.
 *
 * The map_statistics record preserves its six logical-map integer values and
 * uses metrics, in order, for published nodes, current live nodes, live-node
 * high water/limit, and rebuild-log operation high water/limit. Consumers
 * must not treat these copied values as a mutable map-management interface.
 */
struct FrameLogCounters {
  core::OutputCounters core_outputs;
  core::MapMemoryStatistics map_memory;
  ResultQueueSnapshot result_queue;
  std::uint64_t delivery_sequence = 0;
};

// Returns all manifest descriptors in exact frozen order.
const std::array<RuntimeLogDescriptor, 29>&
allRuntimeLogDescriptors() noexcept;

// Returns the descriptor for one closed reason without string lookup.
const RuntimeLogDescriptor& runtimeLogDescriptor(
    RuntimeLogReason reason) noexcept;

// Emits one of the four construction-thread fatal records exactly once.
bool emitConstructionLog(
    RuntimeLogSink& sink,
    ConstructionLogFailure failure) noexcept;

/** Output-thread owner of fixed once, session, delta, and throttle state. */
class RuntimeLogger {
 public:
  using Clock = std::chrono::steady_clock;
  using TimePoint = Clock::time_point;

  // Borrows the serial sink for the logger's entire output-thread lifetime.
  explicit RuntimeLogger(RuntimeLogSink& sink) noexcept;

  // Emits startup/input-health records from one D5-29 diagnostic snapshot.
  bool consumeDiagnostics(
      const InputDiagnosticsSnapshot& diagnostics,
      TimePoint now) noexcept;

  // Emits delta warnings and the two per-retained-result debug records.
  bool consumeFrame(
      const core::FrameResult& result,
      const FrameLogCounters& counters,
      TimePoint now) noexcept;

  // Starts one session and resets only manifest-declared session state.
  bool consumeSessionStarted(
      const core::SessionStarted& event) noexcept;

  // Logs one cold interruption and the flushed old-session summary.
  bool consumeSessionInterrupted(
      const core::SessionInterrupted& event) noexcept;

  // Logs initialization at most once for the active session.
  bool consumeImuInitialization(
      const core::ImuInitializationCompleted& event) noexcept;

  // Logs a terminal core event without replacing its typed reason.
  bool consumeTerminalFault(const core::TerminalFault& event) noexcept;

  // Logs the first typed producer fault with its original reason and source.
  bool consumeAdapterFault(const QueuedAdapterFault& fault) noexcept;

  // Logs one node-requested or external-context cancellation observation.
  bool consumeCancellation(CancellationReason reason) noexcept;

  // Logs one successfully written and flushed nonempty PCD segment.
  bool consumePcdSegmentSaved(std::uint64_t segment_index) noexcept;

  // Logs the exact terminal PCD status without retrying the PCD operation.
  bool consumePcdFailure(RuntimeOutputStatus status) noexcept;

  // Logs a non-PCD terminal sink failure unless this logger already failed.
  bool consumeRuntimeSinkFailure(std::uint64_t stage_code) noexcept;

  // Logs any active-session summary followed by normal shutdown completion.
  bool consumeShutdownComplete() noexcept;

  // Returns true after the first underlying log-sink failure.
  bool failed() const noexcept;

 private:
  struct ThrottleState {
    bool emitted = false;
    TimePoint next_allowed{};
  };

  // Emits one record and permanently latches the first log-sink failure.
  bool emit(RuntimeLogRecord record) noexcept;

  // Emits a record only when its output-thread steady-clock key is eligible.
  bool emitThrottled(
      ThrottleState& throttle,
      std::chrono::milliseconds period,
      RuntimeLogRecord record,
      TimePoint now) noexcept;

  // Emits diagnostics whose cumulative counts advanced since the last slot.
  bool consumeDiagnosticDeltas(
      const InputDiagnosticsSnapshot& current,
      TimePoint now) noexcept;

  // Emits one non-accepted core-status key family for a sensor source.
  bool consumeCoreStatusDeltas(
      const std::array<std::uint64_t, 6>& current,
      std::array<std::uint64_t, 6>& previous,
      std::array<ThrottleState, 5>& throttles,
      RuntimeLogSubject subject,
      TimePoint now) noexcept;

  // Clears only state marked session_reset=true in the frozen manifest.
  void resetSessionState() noexcept;

  RuntimeLogSink& sink_;
  InputDiagnosticsSnapshot previous_diagnostics_{};
  core::OutputCounters previous_core_outputs_{};
  ResultQueueSnapshot previous_result_queue_{};
  std::array<ThrottleState, 2> adapter_throttles_{};
  std::array<ThrottleState, 5> lidar_core_throttles_{};
  std::array<ThrottleState, 5> imu_core_throttles_{};
  ThrottleState overwrite_throttle_{};
  ThrottleState pool_throttle_{};
  ThrottleState dropped_throttle_{};
  ThrottleState no_points_throttle_{};
  std::uint64_t active_session_id_ = 0;
  bool startup_emitted_ = false;
  bool dds_lidar_emitted_ = false;
  bool dds_imu_emitted_ = false;
  bool queue_capacity_emitted_ = false;
  bool imu_initialized_emitted_ = false;
  bool session_summary_emitted_ = false;
  bool adapter_fault_emitted_ = false;
  bool core_fault_emitted_ = false;
  bool cancellation_emitted_ = false;
  bool terminal_error_emitted_ = false;
  bool shutdown_emitted_ = false;
  bool sink_failed_ = false;
};

}  // namespace ros2
}  // namespace fast_lio

#endif  // FAST_LIO_ROS2_RUNTIME_LOGGER_HPP
