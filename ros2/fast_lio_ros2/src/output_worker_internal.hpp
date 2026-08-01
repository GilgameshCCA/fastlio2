#ifndef FAST_LIO_ROS2_OUTPUT_WORKER_INTERNAL_HPP
#define FAST_LIO_ROS2_OUTPUT_WORKER_INTERNAL_HPP

#include <cstddef>
#include <cstdint>
#include <optional>

#include "output_worker.hpp"

namespace fast_lio {
namespace ros2 {
namespace detail {

/**
 * Internal pure helpers for building worker masks and termination causes.
 *
 * OutputWorker passes its current TerminalSnapshot to these functions; for
 * example, resetCurrentConsumption() starts one source audit. The helpers own
 * no channel, sink, or thread state and must not perform side effects or be used
 * as a public extension point outside the worker implementation and tests.
 */

constexpr std::uint64_t kAllResultSinkMask = 0x07ffU;

// Returns every local sink bit strictly after the failing position.
inline std::uint64_t maskAfter(std::size_t position, std::size_t count) {
  const std::uint64_t all = (std::uint64_t{1} << count) - 1U;
  const std::uint64_t through_current =
      (std::uint64_t{1} << (position + 1U)) - 1U;
  return all & ~through_current;
}

// Returns one termination kind for a non-success sink disposition.
inline TerminationKind terminationKind(SinkStatus status) {
  if (status == SinkStatus::kNodeRequestedCancellation) {
    return TerminationKind::kNodeRequested;
  }
  if (status == SinkStatus::kExternalContextCancellation) {
    return TerminationKind::kExternalContext;
  }
  return TerminationKind::kConsumerFault;
}

// Returns whether a cause arose between ordered sources.
inline bool isUnorderedCause(const TerminationCause& cause) {
  return cause.source == ConsumptionSource::kInputDiagnostics ||
      cause.source == ConsumptionSource::kLifecycle;
}

// Clears per-source masks and flags before starting one sink sequence.
inline void resetCurrentConsumption(TerminalSnapshot& terminal) {
  terminal.current_item_fully_consumed = false;
  terminal.partial_output = false;
  terminal.incomplete_sink_side_effect_possible = false;
  terminal.completed_sink_mask = 0;
  terminal.failed_sink_mask = 0;
  terminal.cancelled_sink_mask = 0;
  terminal.skipped_after_termination_mask = 0;
}

// Builds one sink failure or cancellation cause for an ordered source.
inline TerminationCause orderedSinkCause(
    SinkStatus status,
    ConsumptionSource source,
    ConsumerFaultStage stage,
    std::uint64_t sequence) {
  TerminationCause cause;
  cause.kind = terminationKind(status);
  cause.source = source;
  cause.stage = status == SinkStatus::kFailure
      ? stage
      : ConsumerFaultStage::kNone;
  cause.delivery_sequence = sequence;
  return cause;
}

// Builds one sink failure or cancellation cause at an optional watermark.
inline TerminationCause unorderedSinkCause(
    SinkStatus status,
    ConsumptionSource source,
    ConsumerFaultStage stage,
    std::optional<std::uint64_t> watermark) {
  TerminationCause cause;
  cause.kind = terminationKind(status);
  cause.source = source;
  cause.stage = status == SinkStatus::kFailure
      ? stage
      : ConsumerFaultStage::kNone;
  cause.delivery_watermark = watermark;
  return cause;
}

}  // namespace detail
}  // namespace ros2
}  // namespace fast_lio

#endif  // FAST_LIO_ROS2_OUTPUT_WORKER_INTERNAL_HPP
