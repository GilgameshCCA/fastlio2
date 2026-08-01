#ifndef FAST_LIO_ROS2_ROS_OUTPUT_PUBLISHER_INTERNAL_HPP
#define FAST_LIO_ROS2_ROS_OUTPUT_PUBLISHER_INTERNAL_HPP

#include <utility>

#include "output_worker.hpp"

namespace fast_lio {
namespace ros2 {
namespace detail {

/**
 * Internal pre/post publication classification shared by every ROS output.
 *
 * The caller supplies a current context-validity observation and exactly one
 * middleware operation. A pre-call cancellation skips that operation; a
 * post-call cancellation conservatively records possible side effects; only
 * an exception while context remains valid becomes a consumer failure.
 *
 * This helper owns no publisher, context, latch, retry, message, or thread.
 * Callers must not invoke it outside the serial publication boundary.
 */

// Executes one middleware call with monotonic latch and context checks.
template <typename ContextValid, typename Publish>
SinkOutcome publishChecked(
    const ShutdownLatch& shutdown_latch,
    ContextValid&& context_valid,
    Publish&& publish) noexcept {
  const auto cancellation = [&shutdown_latch, &context_valid]() noexcept
      -> std::optional<CancellationReason> {
    try {
      return shutdown_latch.classify(context_valid());
    } catch (...) {
      return std::nullopt;
    }
  };
  const auto cancellation_outcome = [](CancellationReason reason,
                                        bool incomplete) noexcept {
    return SinkOutcome{
        reason == CancellationReason::kNodeRequested
            ? SinkStatus::kNodeRequestedCancellation
            : SinkStatus::kExternalContextCancellation,
        incomplete};
  };

  if (const auto reason = cancellation()) {
    return cancellation_outcome(*reason, false);
  }
  try {
    std::forward<Publish>(publish)();
  } catch (...) {
    if (const auto reason = cancellation()) {
      return cancellation_outcome(*reason, true);
    }
    return {SinkStatus::kFailure, true};
  }
  if (const auto reason = cancellation()) {
    return cancellation_outcome(*reason, true);
  }
  return {};
}

}  // namespace detail
}  // namespace ros2
}  // namespace fast_lio

#endif  // FAST_LIO_ROS2_ROS_OUTPUT_PUBLISHER_INTERNAL_HPP
