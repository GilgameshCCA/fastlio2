#include "output_channel.hpp"

#include <algorithm>
#include <utility>

namespace fast_lio {
namespace ros2 {

// Moves one nonempty lease in, dropping the oldest retained lease if full.
bool OutputChannel::enqueueResult(core::FrameResultLease&& lease) {
  std::optional<QueuedFrameResult> dropped;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (result_input_closed_ || !lease) {
      ++rejected_result_count_;
      return false;
    }

    if (result_size_ == kResultCapacity) {
      dropped.emplace(std::move(*result_slots_[result_head_]));
      result_slots_[result_head_].reset();
      result_head_ = (result_head_ + 1U) % kResultCapacity;
      --result_size_;
      ++dropped_oldest_result_count_;
    }

    const std::size_t tail =
        (result_head_ + result_size_) % kResultCapacity;
    result_slots_[tail].emplace(QueuedFrameResult{
        next_delivery_sequence_, std::move(lease)});
    ++next_delivery_sequence_;
    ++result_size_;
    ++accepted_result_count_;
    result_high_watermark_ =
        std::max(result_high_watermark_, result_size_);
    const std::uint64_t session_id =
        result_slots_[tail]->lease->session_id;
    if (result_size_ == kResultCapacity && session_id != 0U &&
        session_id != last_capacity_reached_session_id_) {
      last_capacity_reached_session_id_ = session_id;
      ++capacity_reached_session_count_;
    }
  }
  condition_.notify_one();
  return true;
}

// Copies one event into the FIFO or latches overflow without replacing it.
bool OutputChannel::enqueueEvent(core::ControlEvent event) {
  bool accepted = true;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (event_input_closed_) {
      ++rejected_event_count_;
      return false;
    }

    if (event_size_ == kEventCapacity) {
      ++rejected_event_count_;
      ++event_overflow_count_;
      first_adapter_fault_.emplace(QueuedAdapterFault{
          next_delivery_sequence_,
          AdapterFaultReason::kEventFifoOverflow,
          AdapterFaultSource::kControlEventCallback});
      ++next_delivery_sequence_;
      adapter_fault_pending_ = true;
      result_input_closed_ = true;
      event_input_closed_ = true;
      diagnostic_input_closed_ = true;
      accepted = false;
    } else {
      const std::size_t tail =
          (event_head_ + event_size_) % kEventCapacity;
      event_slots_[tail].emplace(QueuedControlEvent{
          next_delivery_sequence_, std::move(event)});
      ++next_delivery_sequence_;
      ++event_size_;
      ++accepted_event_count_;
      event_high_watermark_ =
          std::max(event_high_watermark_, event_size_);
    }
  }
  condition_.notify_one();
  return accepted;
}

// Latches the first explicit producer fault and counts later fault reports.
bool OutputChannel::reportAdapterFault(
    AdapterFaultReason reason,
    AdapterFaultSource source) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (first_adapter_fault_.has_value()) {
      ++secondary_adapter_fault_count_;
      ++rejected_adapter_fault_count_;
      return false;
    }
    if (result_input_closed_ && event_input_closed_ &&
        diagnostic_input_closed_) {
      ++rejected_adapter_fault_count_;
      return false;
    }

    first_adapter_fault_.emplace(QueuedAdapterFault{
        next_delivery_sequence_, reason, source});
    ++next_delivery_sequence_;
    adapter_fault_pending_ = true;
    result_input_closed_ = true;
    event_input_closed_ = true;
    diagnostic_input_closed_ = true;
  }
  condition_.notify_one();
  return true;
}

// Moves the earliest result out only when no earlier ordered head exists.
std::optional<QueuedFrameResult> OutputChannel::tryPopResult() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (cancellation_reason_ || result_size_ == 0) {
    return std::nullopt;
  }

  const std::uint64_t sequence =
      result_slots_[result_head_]->delivery_sequence;
  if ((event_size_ > 0 &&
       event_slots_[event_head_]->delivery_sequence < sequence) ||
      (adapter_fault_pending_ &&
       first_adapter_fault_->delivery_sequence < sequence)) {
    return std::nullopt;
  }

  std::optional<QueuedFrameResult> result;
  result.emplace(std::move(*result_slots_[result_head_]));
  result_slots_[result_head_].reset();
  result_head_ = (result_head_ + 1U) % kResultCapacity;
  --result_size_;
  return result;
}

// Moves the globally earliest result, event, or pending fault out.
std::optional<OrderedChannelItem> OutputChannel::tryPopNextOrdered() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (cancellation_reason_ || !hasOrderedWorkLocked()) {
    return std::nullopt;
  }
  return popNextOrderedLocked();
}

// Waits without polling and selects ordered, diagnostic, or closed work.
ChannelWork OutputChannel::waitForWork() {
  std::unique_lock<std::mutex> lock(mutex_);
  condition_.wait(lock, [this] {
    return cancellation_reason_.has_value() || hasOrderedWorkLocked() ||
        diagnostic_dirty_ ||
        (result_input_closed_ && event_input_closed_ &&
         diagnostic_input_closed_);
  });
  if (cancellation_reason_) {
    return ChannelWork{ChannelCancellation{*cancellation_reason_}};
  }
  if (hasOrderedWorkLocked()) {
    return ChannelWork{popNextOrderedLocked()};
  }
  if (diagnostic_dirty_) {
    InputDiagnosticsSnapshot snapshot = diagnosticsSnapshotLocked();
    diagnostic_dirty_ = false;
    pending_diagnostic_reason_.reset();
    return ChannelWork{std::move(snapshot)};
  }
  return ChannelWork{ChannelClosed{}};
}

// Latches the first lifecycle cancellation and closes all producer inputs.
bool OutputChannel::requestCancellation(CancellationReason reason) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (cancellation_reason_) {
      return false;
    }
    cancellation_reason_ = reason;
    result_input_closed_ = true;
    event_input_closed_ = true;
    diagnostic_input_closed_ = true;
  }
  condition_.notify_all();
  return true;
}

// Closes only the result producer entrance; retained items remain poppable.
bool OutputChannel::closeResultInput() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (result_input_closed_) {
    return false;
  }
  result_input_closed_ = true;
  return true;
}

// Closes all producer entrances while leaving retained ordered items readable.
bool OutputChannel::closeInputs() {
  bool changed = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    changed = !result_input_closed_ || !event_input_closed_ ||
        !diagnostic_input_closed_;
    result_input_closed_ = true;
    event_input_closed_ = true;
    diagnostic_input_closed_ = true;
  }
  if (changed) {
    condition_.notify_all();
  }
  return changed;
}

// Closes inputs and releases every not-started item outside the channel lock.
PendingReleaseSnapshot OutputChannel::closeAndReleasePending() {
  std::array<std::optional<QueuedFrameResult>, kResultCapacity>
      released_results;
  PendingReleaseSnapshot snapshot;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    result_input_closed_ = true;
    event_input_closed_ = true;
    diagnostic_input_closed_ = true;
    snapshot.diagnostics = diagnosticsSnapshotLocked();

    for (std::size_t index = 0; index < result_size_; ++index) {
      const std::size_t slot = (result_head_ + index) % kResultCapacity;
      released_results[index].emplace(
          std::move(*result_slots_[slot]));
      result_slots_[slot].reset();
      ++snapshot.counts.results;
    }
    result_head_ = 0;
    result_size_ = 0;

    for (std::size_t index = 0; index < event_size_; ++index) {
      const std::size_t slot = (event_head_ + index) % kEventCapacity;
      if (!snapshot.terminal_fault &&
          std::holds_alternative<core::TerminalFault>(
              event_slots_[slot]->event)) {
        snapshot.terminal_fault = *event_slots_[slot];
      }
      event_slots_[slot].reset();
      ++snapshot.counts.control_events;
    }
    event_head_ = 0;
    event_size_ = 0;

    if (adapter_fault_pending_) {
      snapshot.adapter_fault = first_adapter_fault_;
      snapshot.counts.producer_faults = 1;
      adapter_fault_pending_ = false;
    }
    diagnostic_dirty_ = false;
    pending_diagnostic_reason_.reset();
    cancellation_reason_.reset();
  }
  condition_.notify_all();
  return snapshot;
}

// Copies bounded result counts without exposing slots, leases, or the lock.
ResultQueueSnapshot OutputChannel::resultSnapshot() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return {
      kResultCapacity,
      result_size_,
      result_high_watermark_,
      accepted_result_count_,
      dropped_oldest_result_count_,
      rejected_result_count_,
      capacity_reached_session_count_,
      result_input_closed_};
}

// Copies bounded event counts without exposing slots, events, or the lock.
EventQueueSnapshot OutputChannel::eventSnapshot() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return {
      kEventCapacity,
      event_size_,
      event_high_watermark_,
      accepted_event_count_,
      rejected_event_count_,
      event_overflow_count_,
      event_input_closed_};
}

// Copies the immutable first fault and secondary/rejected fault counts.
AdapterFaultSnapshot OutputChannel::adapterFaultSnapshot() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return {
      first_adapter_fault_,
      secondary_adapter_fault_count_,
      rejected_adapter_fault_count_,
      adapter_fault_pending_,
      result_input_closed_ && event_input_closed_ &&
          diagnostic_input_closed_};
}

// Returns whether any result, event, or producer fault is selectable.
bool OutputChannel::hasOrderedWorkLocked() const {
  return result_size_ > 0 || event_size_ > 0 || adapter_fault_pending_;
}

// Moves the smallest ordered head; the caller must hold mutex_.
OrderedChannelItem OutputChannel::popNextOrderedLocked() {
  const bool has_result = result_size_ > 0;
  const bool has_event = event_size_ > 0;
  if (has_result &&
      (!has_event ||
       result_slots_[result_head_]->delivery_sequence <
           event_slots_[event_head_]->delivery_sequence) &&
      (!adapter_fault_pending_ ||
       result_slots_[result_head_]->delivery_sequence <
           first_adapter_fault_->delivery_sequence)) {
    OrderedChannelItem item{
        std::move(*result_slots_[result_head_])};
    result_slots_[result_head_].reset();
    result_head_ = (result_head_ + 1U) % kResultCapacity;
    --result_size_;
    return item;
  }

  if (has_event &&
      (!adapter_fault_pending_ ||
       event_slots_[event_head_]->delivery_sequence <
           first_adapter_fault_->delivery_sequence)) {
    OrderedChannelItem item{std::move(*event_slots_[event_head_])};
    event_slots_[event_head_].reset();
    event_head_ = (event_head_ + 1U) % kEventCapacity;
    --event_size_;
    return item;
  }

  adapter_fault_pending_ = false;
  return OrderedChannelItem{*first_adapter_fault_};
}

// Registers core callbacks that capture only shared channel ownership.
bool registerOutputChannelCallbacks(
    core::FastLioCore& core,
    std::shared_ptr<OutputChannel> channel) {
  if (!channel) {
    return false;
  }
  return core.setResultCallback(
      [channel](core::FrameResultLease&& lease) {
        channel->enqueueResult(std::move(lease));
      }) && core.setEventCallback(
      [channel](const core::ControlEvent& event) {
        channel->enqueueEvent(event);
      });
}

}  // namespace ros2
}  // namespace fast_lio
