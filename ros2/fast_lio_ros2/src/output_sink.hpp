#ifndef FAST_LIO_ROS2_OUTPUT_SINK_HPP
#define FAST_LIO_ROS2_OUTPUT_SINK_HPP

#include <cstddef>
#include <cstdint>
#include <optional>

#include "output_channel.hpp"

namespace fast_lio {
namespace ros2 {

/**
 * Serial side-effect contract between OutputWorker and concrete output code.
 *
 * OutputWorker calls one OutputSink in the frozen enum order; an implementation
 * reports SinkOutcome for each call. A test sink may, for example, fail
 * ResultSink::kTfPublish to audit later skipped bits. Implementations must not
 * re-enter OutputChannel, retain result references beyond a call, throw across
 * this noexcept interface, or reorder side effects internally.
 */

/** Frozen result side-effect order from bit zero through bit ten. */
enum class ResultSink : std::uint8_t {
  kOdometryPublish,
  kTfPublish,
  kCloudRegisteredPublish,
  kCloudRegisteredBodyPublish,
  kPathPublishCommit,
  kPcdAppendOrSegmentWriteCommit,
  kPreStateWrite,
  kPostStateWrite,
  kPositionWrite,
  kTimingWrite,
  kFrameLog,
};

/** Frozen control-event side effects used by the serial output sink. */
enum class ControlEventSink : std::uint8_t {
  kSessionStateResetCommit,
  kSessionStartedLog,
  kPcdSegmentFlush,
  kRuntimeFilesFlush,
  kSessionSummaryLog,
  kSessionStateCloseCommit,
  kImuInitializationLog,
  kTerminalFaultLog,
};

/** Frozen normal-shutdown side effects. */
enum class LifecycleSink : std::uint8_t {
  kPcdFinalFlush,
  kRuntimeFilesFinalFlush,
  kShutdownLog,
};

/** Closed result of one virtual sink invocation. */
enum class SinkStatus {
  kSuccess,
  kFailure,
  kNodeRequestedCancellation,
  kExternalContextCancellation,
};

/** One sink disposition plus conservative partial-side-effect evidence. */
struct SinkOutcome {
  SinkStatus status = SinkStatus::kSuccess;
  bool incomplete_side_effect_possible = false;
};

/** Conversion disposition and the enabled result sink mask. */
struct ResultPreparation {
  SinkOutcome outcome;
  std::uint16_t enabled_sink_mask = 0x07ffU;
};

/** Serial sink contract implemented by later ROS/file/log output modules. */
class OutputSink {
 public:
  // Allows destruction through the worker-owned interface.
  virtual ~OutputSink() = default;

  // Performs side-effect-free conversion and freezes enabled result gates.
  virtual ResultPreparation prepareResult(
      const QueuedFrameResult& result) noexcept = 0;

  // Executes one enabled result side effect in ResultSink order.
  virtual SinkOutcome consumeResultSink(
      ResultSink sink,
      const QueuedFrameResult& result) noexcept = 0;

  // Executes one side effect belonging to the supplied control event.
  virtual SinkOutcome consumeControlEventSink(
      ControlEventSink sink,
      const QueuedControlEvent& event) noexcept = 0;

  // Serializes the first producer fault without changing its primary reason.
  virtual SinkOutcome consumeAdapterFault(
      const QueuedAdapterFault& fault) noexcept = 0;

  // Consumes one merged diagnostic snapshot while ordered sources are idle.
  virtual SinkOutcome consumeInputDiagnostics(
      const InputDiagnosticsSnapshot& diagnostics) noexcept = 0;

  // Logs the selected lifecycle cancellation on the output thread.
  virtual SinkOutcome consumeCancellation(
      CancellationReason reason) noexcept = 0;

  // Reports a cancellation observed while the normal final sinks still ran.
  virtual std::optional<CancellationReason>
  cancellationReason() const noexcept {
    return std::nullopt;
  }

  // Executes one final lifecycle sink in the frozen shutdown order.
  virtual SinkOutcome consumeLifecycleSink(LifecycleSink sink) noexcept = 0;
};

/** Source kind retained in a terminal or cancellation cause. */
enum class ConsumptionSource {
  kResult,
  kControlEvent,
  kProducerFault,
  kInputDiagnostics,
  kLifecycle,
};

/** Stable primary/secondary termination classes. */
enum class TerminationKind {
  kCoreTerminalFault,
  kAdapterFault,
  kConsumerFault,
  kNodeRequested,
  kExternalContext,
};

/** Exact stage at which a consumer-side failure was observed. */
enum class ConsumerFaultStage {
  kNone,
  kResultConversion,
  kResultSink,
  kControlEventSink,
  kProducerFaultSink,
  kInputDiagnosticsSink,
  kCancellationSink,
  kLifecycleSink,
};

/** One auditable termination cause without owning channel work. */
struct TerminationCause {
  TerminationKind kind = TerminationKind::kConsumerFault;
  ConsumptionSource source = ConsumptionSource::kLifecycle;
  ConsumerFaultStage stage = ConsumerFaultStage::kNone;
  std::optional<std::uint64_t> delivery_sequence;
  std::optional<std::uint64_t> delivery_watermark;
  std::optional<ResultSink> result_sink;
  std::optional<ControlEventSink> event_sink;
  std::optional<LifecycleSink> lifecycle_sink;
  std::optional<core::TerminalFaultReason> core_fault_reason;
  std::optional<AdapterFaultReason> adapter_fault_reason;
  std::optional<AdapterFaultSource> adapter_fault_source;
  bool released_without_sink = false;
};

/** Final fixed-size worker state copied after join or for diagnostics. */
struct TerminalSnapshot {
  bool finished = false;
  bool success = false;
  bool consumer_faulted = false;
  bool current_item_fully_consumed = false;
  bool partial_output = false;
  bool incomplete_sink_side_effect_possible = false;
  std::uint64_t completed_sink_mask = 0;
  std::uint64_t failed_sink_mask = 0;
  std::uint64_t cancelled_sink_mask = 0;
  std::uint64_t skipped_after_termination_mask = 0;
  std::uint64_t fully_consumed_count = 0;
  std::uint64_t secondary_cause_count = 0;
  std::size_t shutdown_application_work_units = 0;
  std::optional<std::uint64_t> last_completed_delivery_sequence;
  std::optional<TerminationCause> primary_cause;
  std::optional<TerminationCause> secondary_cause;
  PendingReleaseSnapshot released;
};

}  // namespace ros2
}  // namespace fast_lio

#endif  // FAST_LIO_ROS2_OUTPUT_SINK_HPP
