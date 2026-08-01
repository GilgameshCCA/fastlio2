#include "output_worker.hpp"

#include <utility>
#include <variant>

#include "output_worker_internal.hpp"

namespace fast_lio {
namespace ros2 {
namespace {

// Returns the earliest accepted fault preserved by a pending release.
std::optional<TerminationCause> earliestReleasedFault(
    const PendingReleaseSnapshot& released) {
  std::optional<TerminationCause> terminal;
  if (released.terminal_fault) {
    const auto& event = *released.terminal_fault;
    const auto& fault = std::get<core::TerminalFault>(event.event);
    terminal = TerminationCause{
        TerminationKind::kCoreTerminalFault,
        ConsumptionSource::kControlEvent,
        ConsumerFaultStage::kNone,
        event.delivery_sequence,
        std::nullopt,
        std::nullopt,
        std::nullopt,
        std::nullopt,
        fault.reason,
        std::nullopt,
        std::nullopt,
        true};
  }

  std::optional<TerminationCause> adapter;
  if (released.adapter_fault) {
    const auto& fault = *released.adapter_fault;
    adapter = TerminationCause{
        TerminationKind::kAdapterFault,
        ConsumptionSource::kProducerFault,
        ConsumerFaultStage::kNone,
        fault.delivery_sequence,
        std::nullopt,
        std::nullopt,
        std::nullopt,
        std::nullopt,
        std::nullopt,
        fault.reason,
        fault.source,
        true};
  }

  if (!terminal) {
    return adapter;
  }
  if (!adapter ||
      terminal->delivery_sequence < adapter->delivery_sequence) {
    return terminal;
  }
  return adapter;
}

}  // namespace

// Publishes a permanent node-requested shutdown with release ordering.
void ShutdownLatch::requestNodeShutdown() noexcept {
  node_shutdown_requested_.store(true, std::memory_order_release);
}

// Returns the latch using acquire ordering for dependent shutdown state.
bool ShutdownLatch::nodeShutdownRequested() const noexcept {
  return node_shutdown_requested_.load(std::memory_order_acquire);
}

// Classifies node/external cancellation or returns no cancellation.
std::optional<CancellationReason> ShutdownLatch::classify(
    bool context_valid) const noexcept {
  if (nodeShutdownRequested()) {
    return CancellationReason::kNodeRequested;
  }
  if (!context_valid) {
    return CancellationReason::kExternalContext;
  }
  return std::nullopt;
}

// Retains shared channel/sink ownership until the worker is joined.
OutputWorker::OutputWorker(
    std::shared_ptr<OutputChannel> channel,
    std::shared_ptr<OutputSink> sink,
    TerminalCompletionFunction terminal_completion)
    : channel_(std::move(channel)),
      sink_(std::move(sink)),
      terminal_completion_(std::move(terminal_completion)) {}

// Closes the channel and joins any started worker without throwing.
OutputWorker::~OutputWorker() {
  closeAndJoin();
}

// Starts the one-shot worker thread and reports thread creation failure.
bool OutputWorker::start() noexcept {
  std::lock_guard<std::mutex> lock(join_mutex_);
  if (start_attempted_ || !channel_ || !sink_) {
    return false;
  }
  start_attempted_ = true;
  try {
    thread_ = std::thread([this] { run(); });
  } catch (...) {
    return false;
  }
  return true;
}

// Requests normal close and joins; repeated concurrent calls are harmless.
void OutputWorker::closeAndJoin() noexcept {
  if (channel_) {
    channel_->closeInputs();
  }
  join();
}

// Latches lifecycle cancellation and wakes the worker without joining it.
bool OutputWorker::requestCancellation(CancellationReason reason) {
  return channel_ && channel_->requestCancellation(reason);
}

// Joins a finished or closing worker; repeated concurrent calls are safe.
void OutputWorker::join() noexcept {
  std::lock_guard<std::mutex> lock(join_mutex_);
  if (thread_.joinable() && thread_.get_id() != std::this_thread::get_id()) {
    thread_.join();
  }
}

// Waits with a caller-supplied bound for the terminal snapshot to publish.
bool OutputWorker::waitUntilFinished(
    std::chrono::milliseconds timeout) const {
  std::unique_lock<std::mutex> lock(state_mutex_);
  return state_condition_.wait_for(
      lock, timeout, [this] { return terminal_snapshot_.finished; });
}

// Copies current published terminal state without exposing worker storage.
TerminalSnapshot OutputWorker::terminalSnapshot() const {
  std::lock_guard<std::mutex> lock(state_mutex_);
  return terminal_snapshot_;
}

// Runs the strict ordered/idle-diagnostic/lifecycle scheduling loop.
void OutputWorker::run() noexcept {
  TerminalSnapshot terminal;
  while (true) {
    ChannelWork work = channel_->waitForWork();
    if (std::holds_alternative<ChannelCancellation>(work)) {
      const auto reason = std::get<ChannelCancellation>(work).reason;
      terminal.primary_cause = detail::unorderedSinkCause(
          reason == CancellationReason::kNodeRequested
              ? SinkStatus::kNodeRequestedCancellation
              : SinkStatus::kExternalContextCancellation,
          ConsumptionSource::kLifecycle,
          ConsumerFaultStage::kNone,
          last_completed_sequence_);
      const SinkOutcome outcome = sink_->consumeCancellation(reason);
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
            detail::unorderedSinkCause(
                outcome.status,
                ConsumptionSource::kLifecycle,
                ConsumerFaultStage::kCancellationSink,
                last_completed_sequence_));
      }
      finish(std::move(terminal), false);
      return;
    }
    if (std::holds_alternative<ChannelClosed>(work)) {
      handleLifecycle(terminal);
      return;
    }
    if (std::holds_alternative<InputDiagnosticsSnapshot>(work)) {
      if (handleDiagnostics(
              std::get<InputDiagnosticsSnapshot>(std::move(work)),
              terminal)) {
        return;
      }
      continue;
    }
    if (handleOrdered(
            std::get<OrderedChannelItem>(std::move(work)), terminal)) {
      return;
    }
  }
}

// Releases pending work and publishes exactly one finished snapshot.
void OutputWorker::finish(
    TerminalSnapshot terminal,
    bool current_work_unit) {
  terminal.released = channel_->closeAndReleasePending();
  const std::optional<TerminationCause> released_fault =
      earliestReleasedFault(terminal.released);
  const std::size_t released_fault_count =
      (terminal.released.terminal_fault ? 1U : 0U) +
      (terminal.released.adapter_fault ? 1U : 0U);
  if (released_fault && terminal.primary_cause &&
      detail::isUnorderedCause(*terminal.primary_cause)) {
    TerminationCause unordered = *terminal.primary_cause;
    terminal.primary_cause = released_fault;
    addSecondaryCause(terminal, std::move(unordered));
  } else if (released_fault && !terminal.primary_cause) {
    terminal.primary_cause = released_fault;
  } else if (released_fault) {
    addSecondaryCause(terminal, *released_fault);
  }
  if (released_fault_count > 1U) {
    terminal.secondary_cause_count += released_fault_count - 1U;
  }

  terminal.last_completed_delivery_sequence = last_completed_sequence_;
  terminal.fully_consumed_count = fully_consumed_count_;
  terminal.shutdown_application_work_units =
      (current_work_unit ? 1U : 0U) +
      terminal.released.counts.results +
      terminal.released.counts.control_events +
      terminal.released.counts.producer_faults +
      (terminal.released.diagnostics.dirty ? 1U : 0U);
  terminal.consumer_faulted = terminal.consumer_faulted ||
      (terminal.primary_cause &&
       terminal.primary_cause->kind == TerminationKind::kConsumerFault) ||
      (terminal.secondary_cause &&
       terminal.secondary_cause->kind == TerminationKind::kConsumerFault);
  const bool cancellation_primary = terminal.primary_cause &&
      (terminal.primary_cause->kind == TerminationKind::kNodeRequested ||
       terminal.primary_cause->kind == TerminationKind::kExternalContext);
  const bool secondary_fault = terminal.secondary_cause &&
      terminal.secondary_cause->kind != TerminationKind::kNodeRequested &&
      terminal.secondary_cause->kind != TerminationKind::kExternalContext;
  terminal.success = !terminal.primary_cause ||
      (cancellation_primary && !secondary_fault &&
       released_fault_count == 0U);
  terminal.finished = true;

  TerminalSnapshot published;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    terminal_snapshot_ = std::move(terminal);
    published = terminal_snapshot_;
  }
  state_condition_.notify_all();
  if (terminal_completion_) {
    try {
      terminal_completion_(published);
    } catch (...) {
      // Completion observers cannot change the already-published outcome.
    }
  }
}

// Stores a secondary cause without replacing an already selected primary.
void OutputWorker::addSecondaryCause(
    TerminalSnapshot& terminal,
    TerminationCause cause) {
  ++terminal.secondary_cause_count;
  if (!terminal.secondary_cause) {
    terminal.secondary_cause = std::move(cause);
  }
}

}  // namespace ros2
}  // namespace fast_lio
