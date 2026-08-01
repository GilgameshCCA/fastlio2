#include "runtime_logger.hpp"

namespace fast_lio {
namespace ros2 {
namespace {

constexpr auto kOneSecond = std::chrono::milliseconds(1000);
constexpr auto kFiveSeconds = std::chrono::milliseconds(5000);

// Builds a bounded record for one diagnostic reason and numeric context.
RuntimeLogRecord makeDiagnosticRecord(
    RuntimeLogReason reason,
    RuntimeLogSubject subject = RuntimeLogSubject::kNone,
    std::uint64_t code = 0,
    std::uint64_t value = 0) {
  return {
      runtimeLogDescriptor(reason), subject,
      {code, value, 0, 0, 0, 0}, {}};
}

// Returns adapter rejection totals while excluding the accepted counter.
template <std::size_t N>
std::uint64_t rejectedTotal(const std::array<std::uint64_t, N>& counts) {
  std::uint64_t total = 0;
  for (std::size_t index = 1; index < counts.size(); ++index) {
    total += counts[index];
  }
  return total;
}

}  // namespace

// Emits startup/input-health records from one D5-29 diagnostic snapshot.
bool RuntimeLogger::consumeDiagnostics(
    const InputDiagnosticsSnapshot& diagnostics,
    TimePoint now) noexcept {
  if (!startup_emitted_) {
    startup_emitted_ = true;
    if (!emit(makeDiagnosticRecord(RuntimeLogReason::kStartupComplete))) {
      return false;
    }
  }
  if (!dds_lidar_emitted_) {
    dds_lidar_emitted_ = true;
    if (!emit(makeDiagnosticRecord(
            RuntimeLogReason::kDdsLossUnknown,
            RuntimeLogSubject::kLidar))) {
      return false;
    }
  }
  if (!dds_imu_emitted_) {
    dds_imu_emitted_ = true;
    if (!emit(makeDiagnosticRecord(
            RuntimeLogReason::kDdsLossUnknown,
            RuntimeLogSubject::kImu))) {
      return false;
    }
  }
  return consumeDiagnosticDeltas(diagnostics, now);
}

// Emits diagnostics whose cumulative counts advanced since the last slot.
bool RuntimeLogger::consumeDiagnosticDeltas(
    const InputDiagnosticsSnapshot& current,
    TimePoint now) noexcept {
  const std::uint64_t lidar_rejected = rejectedTotal(current.lidar_adapter_counts);
  const std::uint64_t old_lidar_rejected =
      rejectedTotal(previous_diagnostics_.lidar_adapter_counts);
  const std::uint64_t imu_rejected = rejectedTotal(current.imu_adapter_counts);
  const std::uint64_t old_imu_rejected =
      rejectedTotal(previous_diagnostics_.imu_adapter_counts);
  const bool lidar_adapter_advanced = lidar_rejected > old_lidar_rejected;
  const bool imu_adapter_advanced = imu_rejected > old_imu_rejected;
  const bool overwrite_advanced = current.overwritten_reason_count >
      previous_diagnostics_.overwritten_reason_count;
  const bool lidar_gap_advanced = current.lidar_delivery_gap >
      previous_diagnostics_.lidar_delivery_gap;
  const bool imu_gap_advanced = current.imu_delivery_gap >
      previous_diagnostics_.imu_delivery_gap;

  if (lidar_adapter_advanced && !emitThrottled(
          adapter_throttles_[0], kOneSecond,
          makeDiagnosticRecord(
              RuntimeLogReason::kInputAdapterRejected,
              RuntimeLogSubject::kLidar, 0, lidar_rejected),
          now)) {
    return false;
  }
  if (imu_adapter_advanced && !emitThrottled(
          adapter_throttles_[1], kOneSecond,
          makeDiagnosticRecord(
              RuntimeLogReason::kInputAdapterRejected,
              RuntimeLogSubject::kImu, 0, imu_rejected),
          now)) {
    return false;
  }
  if (!consumeCoreStatusDeltas(
          current.lidar_core_status_counts,
          previous_diagnostics_.lidar_core_status_counts,
          lidar_core_throttles_, RuntimeLogSubject::kLidar, now) ||
      !consumeCoreStatusDeltas(
          current.imu_core_status_counts,
          previous_diagnostics_.imu_core_status_counts,
          imu_core_throttles_, RuntimeLogSubject::kImu, now) ||
      !consumeCoreStatusDeltas(
          current.discontinuity_core_status_counts,
          previous_diagnostics_.discontinuity_core_status_counts,
          discontinuity_core_throttles_,
          RuntimeLogSubject::kDiscontinuity, now)) {
    return false;
  }
  if (overwrite_advanced && !emitThrottled(
          overwrite_throttle_, kFiveSeconds,
          makeDiagnosticRecord(
              RuntimeLogReason::kInputReasonOverwritten,
              RuntimeLogSubject::kNone, 0,
              current.overwritten_reason_count),
          now)) {
    return false;
  }
  if (lidar_gap_advanced && !emitThrottled(
          delivery_gap_throttles_[0], kFiveSeconds,
          makeDiagnosticRecord(
              RuntimeLogReason::kInputDeliveryGap,
              RuntimeLogSubject::kLidar, 0,
              current.lidar_delivery_gap),
          now)) {
    return false;
  }
  if (imu_gap_advanced && !emitThrottled(
          delivery_gap_throttles_[1], kFiveSeconds,
          makeDiagnosticRecord(
              RuntimeLogReason::kInputDeliveryGap,
              RuntimeLogSubject::kImu, 0,
              current.imu_delivery_gap),
          now)) {
    return false;
  }
  previous_diagnostics_ = current;
  return true;
}

// Emits one non-accepted core-status key family for a sensor source.
bool RuntimeLogger::consumeCoreStatusDeltas(
    const std::array<std::uint64_t, 6>& current,
    std::array<std::uint64_t, 6>& previous,
    std::array<ThrottleState, 5>& throttles,
    RuntimeLogSubject subject,
    TimePoint now) noexcept {
  for (std::size_t index = 1; index < current.size(); ++index) {
    const bool advanced = current[index] > previous[index];
    previous[index] = current[index];
    if (advanced && !emitThrottled(
            throttles[index - 1U], kOneSecond,
            makeDiagnosticRecord(
                RuntimeLogReason::kCoreInputNotAccepted,
                subject, index, current[index]),
            now)) {
      return false;
    }
  }
  previous[0] = current[0];
  return true;
}

}  // namespace ros2
}  // namespace fast_lio
