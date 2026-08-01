#ifndef FAST_LIO_ROS2_OUTPUT_CHANNEL_TYPES_HPP
#define FAST_LIO_ROS2_OUTPUT_CHANNEL_TYPES_HPP

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <variant>

#include "fast_lio/core/fast_lio_core.hpp"
#include "fast_lio/core/fast_lio_result.hpp"
#include "input_adapter_status.hpp"

namespace fast_lio {
namespace ros2 {

/**
 * Fixed-size value contract crossing the producer/consumer channel boundary.
 *
 * Producers create queued values and snapshots; the one output worker consumes
 * them by value, for example through ChannelWork. Types here own no thread or
 * mutable channel state. Callers must not use these values to bypass
 * OutputChannel ordering, cancellation, or lease-release rules.
 */

/** One retained public result paired with its process-wide delivery order. */
struct QueuedFrameResult {
  std::uint64_t delivery_sequence = 0;
  core::FrameResultLease lease;
};

/** One immutable core control event paired with its delivery order. */
struct QueuedControlEvent {
  std::uint64_t delivery_sequence = 0;
  core::ControlEvent event;
};

/** Closed producer-side adapter-fault reasons exposed to the output worker. */
enum class AdapterFaultReason {
  kEventFifoOverflow,
  kAdapterFault,
};

/** Closed callback sources retained with the first producer-side fault. */
enum class AdapterFaultSource {
  kControlEventCallback,
  kResultCallback,
};

/** The first producer fault paired with its place in the delivery order. */
struct QueuedAdapterFault {
  std::uint64_t delivery_sequence = 0;
  AdapterFaultReason reason = AdapterFaultReason::kAdapterFault;
  AdapterFaultSource source = AdapterFaultSource::kResultCallback;
};

/** Move-only union consumed by the single ordered output worker. */
using OrderedChannelItem = std::variant<
    QueuedFrameResult,
    QueuedControlEvent,
    QueuedAdapterFault>;

/** Read-only result-side counters copied under the channel lock. */
struct ResultQueueSnapshot {
  std::size_t capacity = 0;
  std::size_t size = 0;
  std::size_t high_watermark = 0;
  std::uint64_t accepted_count = 0;
  std::uint64_t dropped_oldest_count = 0;
  std::uint64_t rejected_count = 0;
  // Sessions in which this queue first reached its fixed capacity.
  std::uint64_t capacity_reached_session_count = 0;
  bool input_closed = false;
};

/** Read-only event FIFO counters copied under the channel lock. */
struct EventQueueSnapshot {
  std::size_t capacity = 0;
  std::size_t size = 0;
  std::size_t high_watermark = 0;
  std::uint64_t accepted_count = 0;
  std::uint64_t rejected_count = 0;
  std::uint64_t overflow_count = 0;
  bool input_closed = false;
};

/** Read-only first-fault state copied without exposing the channel lock. */
struct AdapterFaultSnapshot {
  std::optional<QueuedAdapterFault> first_fault;
  std::uint64_t secondary_count = 0;
  std::uint64_t rejected_count = 0;
  bool pending = false;
  bool all_inputs_closed = false;
};

/** Frozen latest reasons produced by input callbacks and DDS evidence. */
enum class InputDiagnosticReason {
  kLidarPointCountMismatch,
  kLidarNonFiniteTimestamp,
  kLidarNonFinitePointCoordinate,
  kImuNonFiniteTimestamp,
  kImuNonFiniteSpecificForce,
  kImuNonFiniteAngularVelocity,
  kLidarCoreInputNotAccepted,
  kImuCoreInputNotAccepted,
  kDiscontinuityCoreInputNotAccepted,
  kLidarDeliveryGap,
  kImuDeliveryGap,
};

/** Current target's closed DDS loss-evidence state. */
enum class DdsLossEvidence {
  kUnknown,
};

/** Fixed by-value input health state selected only at ordered idle. */
struct InputDiagnosticsSnapshot {
  // Array order matches the corresponding closed adapter/status enum.
  std::array<std::uint64_t, 4> lidar_adapter_counts{};
  std::array<std::uint64_t, 4> imu_adapter_counts{};
  std::array<std::uint64_t, 6> lidar_core_status_counts{};
  std::array<std::uint64_t, 6> imu_core_status_counts{};
  std::array<std::uint64_t, 6> discontinuity_core_status_counts{};
  std::uint64_t lidar_delivery_gap = 0;
  std::uint64_t imu_delivery_gap = 0;
  std::uint64_t overwritten_reason_count = 0;
  std::uint64_t snapshot_generation = 0;
  std::optional<InputDiagnosticReason> pending_reason;
  DdsLossEvidence lidar_dds_loss = DdsLossEvidence::kUnknown;
  DdsLossEvidence imu_dds_loss = DdsLossEvidence::kUnknown;
  bool dirty = false;
  bool input_closed = false;
};

/** Closed lifecycle cancellation classifications accepted by the channel. */
enum class CancellationReason {
  kNodeRequested,
  kExternalContext,
};

/** Marker selected before pending work after lifecycle cancellation. */
struct ChannelCancellation {
  CancellationReason reason = CancellationReason::kNodeRequested;
};

/** Marker returned after every input is closed and no work remains. */
struct ChannelClosed {};

/** One lock-linearized unit selected for the single output thread. */
using ChannelWork = std::variant<
    OrderedChannelItem,
    InputDiagnosticsSnapshot,
    ChannelCancellation,
    ChannelClosed>;

/** Fixed classification counts for items released without sink invocation. */
struct ReleasedItemCounts {
  std::size_t results = 0;
  std::size_t control_events = 0;
  std::size_t producer_faults = 0;
};

/** State atomically frozen when the output worker truncates pending work. */
struct PendingReleaseSnapshot {
  ReleasedItemCounts counts;
  std::optional<QueuedControlEvent> terminal_fault;
  std::optional<QueuedAdapterFault> adapter_fault;
  InputDiagnosticsSnapshot diagnostics;
};

}  // namespace ros2
}  // namespace fast_lio

#endif  // FAST_LIO_ROS2_OUTPUT_CHANNEL_TYPES_HPP
