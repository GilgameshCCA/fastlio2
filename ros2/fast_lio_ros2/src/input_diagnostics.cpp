#include "output_channel.hpp"

#include <utility>

namespace fast_lio {
namespace ros2 {

static_assert(
    static_cast<std::size_t>(Mid360ConversionStatus::kNonFinitePointCoordinate)
        == 3U,
    "LiDAR diagnostics require four contiguous adapter outcomes");
static_assert(
    static_cast<std::size_t>(ImuConversionStatus::kNonFiniteAngularVelocity)
        == 3U,
    "IMU diagnostics require four contiguous adapter outcomes");
static_assert(
    static_cast<std::size_t>(core::InputStatus::kTerminal) == 5U,
    "input diagnostics require six contiguous core outcomes");

// Merges one LiDAR adapter outcome and its optional core disposition.
bool OutputChannel::updateLidarDiagnostics(
    Mid360ConversionStatus adapter_status,
    std::optional<core::InputStatus> core_status) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (diagnostic_input_closed_) {
      return false;
    }

    ++lidar_adapter_counts_[static_cast<std::size_t>(adapter_status)];
    std::optional<InputDiagnosticReason> reason;
    switch (adapter_status) {
      case Mid360ConversionStatus::kAccepted:
        break;
      case Mid360ConversionStatus::kPointCountMismatch:
        reason = InputDiagnosticReason::kLidarPointCountMismatch;
        break;
      case Mid360ConversionStatus::kNonFiniteTimestamp:
        reason = InputDiagnosticReason::kLidarNonFiniteTimestamp;
        break;
      case Mid360ConversionStatus::kNonFinitePointCoordinate:
        reason = InputDiagnosticReason::kLidarNonFinitePointCoordinate;
        break;
    }
    if (adapter_status == Mid360ConversionStatus::kAccepted && core_status) {
      ++lidar_core_status_counts_[
          static_cast<std::size_t>(*core_status)];
      if (*core_status != core::InputStatus::kAccepted) {
        reason = InputDiagnosticReason::kLidarCoreInputNotAccepted;
      }
    }
    markDiagnosticsUpdatedLocked(reason);
  }
  condition_.notify_one();
  return true;
}

// Merges one IMU adapter outcome and its optional core disposition.
bool OutputChannel::updateImuDiagnostics(
    ImuConversionStatus adapter_status,
    std::optional<core::InputStatus> core_status) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (diagnostic_input_closed_) {
      return false;
    }

    ++imu_adapter_counts_[static_cast<std::size_t>(adapter_status)];
    std::optional<InputDiagnosticReason> reason;
    switch (adapter_status) {
      case ImuConversionStatus::kAccepted:
        break;
      case ImuConversionStatus::kNonFiniteTimestamp:
        reason = InputDiagnosticReason::kImuNonFiniteTimestamp;
        break;
      case ImuConversionStatus::kNonFiniteSpecificForce:
        reason = InputDiagnosticReason::kImuNonFiniteSpecificForce;
        break;
      case ImuConversionStatus::kNonFiniteAngularVelocity:
        reason = InputDiagnosticReason::kImuNonFiniteAngularVelocity;
        break;
    }
    if (adapter_status == ImuConversionStatus::kAccepted && core_status) {
      ++imu_core_status_counts_[static_cast<std::size_t>(*core_status)];
      if (*core_status != core::InputStatus::kAccepted) {
        reason = InputDiagnosticReason::kImuCoreInputNotAccepted;
      }
    }
    markDiagnosticsUpdatedLocked(reason);
  }
  condition_.notify_one();
  return true;
}

// Counts one adapter discontinuity notification disposition.
bool OutputChannel::updateDiscontinuityDiagnostics(
    core::InputStatus status) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (diagnostic_input_closed_) {
      return false;
    }
    ++discontinuity_core_status_counts_[static_cast<std::size_t>(status)];
    const std::optional<InputDiagnosticReason> reason =
        status == core::InputStatus::kAccepted
        ? std::nullopt
        : std::optional<InputDiagnosticReason>{
              InputDiagnosticReason::kDiscontinuityCoreInputNotAccepted};
    markDiagnosticsUpdatedLocked(reason);
  }
  condition_.notify_one();
  return true;
}

// Adds a LiDAR end-to-end gap without relabeling it as DDS loss.
bool OutputChannel::addLidarDeliveryGap(std::uint64_t count) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (diagnostic_input_closed_) {
      return false;
    }
    lidar_delivery_gap_ += count;
    markDiagnosticsUpdatedLocked(
        InputDiagnosticReason::kLidarDeliveryGap);
  }
  condition_.notify_one();
  return true;
}

// Adds an IMU end-to-end gap without relabeling it as DDS loss.
bool OutputChannel::addImuDeliveryGap(std::uint64_t count) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (diagnostic_input_closed_) {
      return false;
    }
    imu_delivery_gap_ += count;
    markDiagnosticsUpdatedLocked(InputDiagnosticReason::kImuDeliveryGap);
  }
  condition_.notify_one();
  return true;
}

// Takes one dirty diagnostic only when every ordered head is empty.
std::optional<InputDiagnosticsSnapshot>
OutputChannel::tryTakeDiagnostics() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (cancellation_reason_ || hasOrderedWorkLocked() || !diagnostic_dirty_) {
    return std::nullopt;
  }
  InputDiagnosticsSnapshot snapshot = diagnosticsSnapshotLocked();
  diagnostic_dirty_ = false;
  pending_diagnostic_reason_.reset();
  return snapshot;
}

// Copies current diagnostics without clearing dirty state or pending reason.
InputDiagnosticsSnapshot OutputChannel::diagnosticsSnapshot() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return diagnosticsSnapshotLocked();
}

// Copies current fixed diagnostic state; the caller must hold mutex_.
InputDiagnosticsSnapshot OutputChannel::diagnosticsSnapshotLocked() const {
  return {
      lidar_adapter_counts_,
      imu_adapter_counts_,
      lidar_core_status_counts_,
      imu_core_status_counts_,
      discontinuity_core_status_counts_,
      lidar_delivery_gap_,
      imu_delivery_gap_,
      overwritten_diagnostic_reason_count_,
      diagnostic_generation_,
      pending_diagnostic_reason_,
      DdsLossEvidence::kUnknown,
      DdsLossEvidence::kUnknown,
      diagnostic_dirty_,
      diagnostic_input_closed_};
}

// Advances one dirty generation and optionally replaces pending reason.
void OutputChannel::markDiagnosticsUpdatedLocked(
    std::optional<InputDiagnosticReason> reason) {
  if (reason && pending_diagnostic_reason_) {
    ++overwritten_diagnostic_reason_count_;
  }
  if (reason) {
    pending_diagnostic_reason_ = reason;
  }
  ++diagnostic_generation_;
  diagnostic_dirty_ = true;
}

}  // namespace ros2
}  // namespace fast_lio
