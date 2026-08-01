#ifndef FAST_LIO_ROS2_OUTPUT_CHANNEL_HPP
#define FAST_LIO_ROS2_OUTPUT_CHANNEL_HPP

#include <array>
#include <cstddef>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>

#include "output_channel_types.hpp"

namespace fast_lio {
namespace ros2 {
namespace test {
class OutputChannelTestAccess;
}  // namespace test

/**
 * Fixed-capacity ordered handoff from core callbacks to one output consumer.
 *
 * Public contract:
 * - Results use exactly four fixed slots and drop the oldest result when full.
 * - Events use exactly eight fixed FIFO slots and never drop an accepted event.
 * - A ninth event latches one independent AdapterFault and closes all inputs.
 * - Accepted results, events, and the first producer fault receive one shared
 *   monotonic delivery_sequence under the channel lock.
 * - waitForWork() merges the three heads by their sequence. No callback invokes
 *   ROS, file, log, or user sink code while holding this lock.
 *
 * Example:
 *   channel.enqueueEvent(event);
 *   ChannelWork work = channel.waitForWork();
 *   consume(std::move(work));
 *
 * The module does not copy result leases, grow queue storage, start a thread,
 * or expose mutable slots. Callers must not add a second consumer or bypass
 * waitForWork() when more than the result source is active.
 */
class OutputChannel {
 public:
  // Frozen caller-owned result capacity Q.
  static constexpr std::size_t kResultCapacity = 4;
  // Frozen lossless control-event FIFO capacity.
  static constexpr std::size_t kEventCapacity = 8;

  // Creates an open empty channel whose first ordered sequence is one.
  OutputChannel() = default;
  // Releases any retained leases when the channel owner is destroyed.
  ~OutputChannel() = default;

  // A live channel lock and its owned leases cannot be copied.
  OutputChannel(const OutputChannel&) = delete;
  // A live channel lock and its owned leases cannot be copy-assigned.
  OutputChannel& operator=(const OutputChannel&) = delete;
  // A live synchronization address cannot move.
  OutputChannel(OutputChannel&&) = delete;
  // A live synchronization address cannot be move-assigned.
  OutputChannel& operator=(OutputChannel&&) = delete;

  // Moves one nonempty lease in, dropping the oldest retained lease if full.
  bool enqueueResult(core::FrameResultLease&& lease);

  // Copies one event into the lossless FIFO or latches overflow on the ninth.
  bool enqueueEvent(core::ControlEvent event);

  // Latches the first explicit producer fault and counts later fault reports.
  bool reportAdapterFault(
      AdapterFaultReason reason,
      AdapterFaultSource source);

  // Merges one LiDAR adapter outcome and its optional core disposition.
  bool updateLidarDiagnostics(
      Mid360ConversionStatus adapter_status,
      std::optional<core::InputStatus> core_status);

  // Merges one IMU adapter outcome and its optional core disposition.
  bool updateImuDiagnostics(
      ImuConversionStatus adapter_status,
      std::optional<core::InputStatus> core_status);

  // Waits without polling and selects ordered, diagnostic, or closed work.
  ChannelWork waitForWork();

  // Latches the first lifecycle cancellation and closes all producer inputs.
  bool requestCancellation(CancellationReason reason);

  // Closes only the result producer entrance; retained items remain poppable.
  bool closeResultInput();

  // Closes result, event, and future diagnostic producer entrances together.
  bool closeInputs();

  // Closes inputs and releases every not-started item outside the channel lock.
  PendingReleaseSnapshot closeAndReleasePending();

  // Copies bounded result counts without exposing slots, leases, or the lock.
  ResultQueueSnapshot resultSnapshot() const;

  // Copies bounded event counts without exposing slots, events, or the lock.
  EventQueueSnapshot eventSnapshot() const;

  // Copies the immutable first fault and secondary/rejected fault counts.
  AdapterFaultSnapshot adapterFaultSnapshot() const;

  // Copies current diagnostics without clearing dirty state or pending reason.
  InputDiagnosticsSnapshot diagnosticsSnapshot() const;

 private:
  friend class test::OutputChannelTestAccess;

  // Counts one source-only test discontinuity notification disposition.
  bool updateDiscontinuityDiagnostics(core::InputStatus status);

  // Adds a source-only test LiDAR gap without relabeling it as DDS loss.
  bool addLidarDeliveryGap(std::uint64_t count);

  // Adds a source-only test IMU gap without relabeling it as DDS loss.
  bool addImuDeliveryGap(std::uint64_t count);

  // Moves the earliest result for source-only queue contract tests.
  std::optional<QueuedFrameResult> tryPopResult();

  // Moves the earliest ordered source for source-only queue contract tests.
  std::optional<OrderedChannelItem> tryPopNextOrdered();

  // Takes one idle diagnostic for source-only scheduling contract tests.
  std::optional<InputDiagnosticsSnapshot> tryTakeDiagnostics();

  // Returns whether any result, event, or producer fault is selectable.
  bool hasOrderedWorkLocked() const;

  // Moves the smallest ordered head; the caller must hold mutex_.
  OrderedChannelItem popNextOrderedLocked();

  // Copies current fixed diagnostic state; the caller must hold mutex_.
  InputDiagnosticsSnapshot diagnosticsSnapshotLocked() const;

  // Advances one dirty generation and optionally replaces pending reason.
  void markDiagnosticsUpdatedLocked(
      std::optional<InputDiagnosticReason> reason);

  mutable std::mutex mutex_;
  std::condition_variable condition_;
  std::array<std::optional<QueuedFrameResult>, kResultCapacity> result_slots_;
  std::array<std::optional<QueuedControlEvent>, kEventCapacity> event_slots_;
  std::optional<QueuedAdapterFault> first_adapter_fault_;
  std::array<std::uint64_t, 4> lidar_adapter_counts_{};
  std::array<std::uint64_t, 4> imu_adapter_counts_{};
  std::array<std::uint64_t, 6> lidar_core_status_counts_{};
  std::array<std::uint64_t, 6> imu_core_status_counts_{};
  std::array<std::uint64_t, 6> discontinuity_core_status_counts_{};
  std::size_t result_head_ = 0;
  std::size_t result_size_ = 0;
  std::size_t result_high_watermark_ = 0;
  std::size_t event_head_ = 0;
  std::size_t event_size_ = 0;
  std::size_t event_high_watermark_ = 0;
  std::uint64_t next_delivery_sequence_ = 1;
  std::uint64_t accepted_result_count_ = 0;
  std::uint64_t dropped_oldest_result_count_ = 0;
  std::uint64_t rejected_result_count_ = 0;
  std::uint64_t capacity_reached_session_count_ = 0;
  std::uint64_t last_capacity_reached_session_id_ = 0;
  std::uint64_t accepted_event_count_ = 0;
  std::uint64_t rejected_event_count_ = 0;
  std::uint64_t event_overflow_count_ = 0;
  std::uint64_t secondary_adapter_fault_count_ = 0;
  std::uint64_t rejected_adapter_fault_count_ = 0;
  std::uint64_t lidar_delivery_gap_ = 0;
  std::uint64_t imu_delivery_gap_ = 0;
  std::uint64_t overwritten_diagnostic_reason_count_ = 0;
  std::uint64_t diagnostic_generation_ = 1;
  std::optional<InputDiagnosticReason> pending_diagnostic_reason_;
  bool result_input_closed_ = false;
  bool event_input_closed_ = false;
  bool diagnostic_input_closed_ = false;
  bool diagnostic_dirty_ = true;
  bool adapter_fault_pending_ = false;
  std::optional<CancellationReason> cancellation_reason_;
};

// Registers core callbacks that capture only shared channel ownership.
bool registerOutputChannelCallbacks(
    core::FastLioCore& core,
    std::shared_ptr<OutputChannel> channel);

}  // namespace ros2
}  // namespace fast_lio

#endif  // FAST_LIO_ROS2_OUTPUT_CHANNEL_HPP
