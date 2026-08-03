#include "runtime_logger.hpp"

namespace fast_lio {
namespace ros2 {
namespace {

constexpr auto kOneSecond = std::chrono::milliseconds(1000);

constexpr std::array<RuntimeLogDescriptor, 29> kDescriptors = {{
    {RuntimeLogReason::kConfigurationInvalid,
     "configuration_invalid", RuntimeLogLevel::kFatal},
    {RuntimeLogReason::kPcdIntervalOutOfRange,
     "pcd_interval_out_of_range", RuntimeLogLevel::kFatal},
    {RuntimeLogReason::kOutputDirectoryFailed,
     "output_directory_failed", RuntimeLogLevel::kFatal},
    {RuntimeLogReason::kCoreStartFailed,
     "core_start_failed", RuntimeLogLevel::kFatal},
    {RuntimeLogReason::kStartupComplete,
     "startup_complete", RuntimeLogLevel::kInfo},
    {RuntimeLogReason::kDdsLossUnknown,
     "dds_loss_unknown", RuntimeLogLevel::kInfo},
    {RuntimeLogReason::kInputAdapterRejected,
     "input_adapter_rejected", RuntimeLogLevel::kWarn},
    {RuntimeLogReason::kCoreInputNotAccepted,
     "core_input_not_accepted", RuntimeLogLevel::kWarn},
    {RuntimeLogReason::kInputReasonOverwritten,
     "input_reason_overwritten", RuntimeLogLevel::kWarn},
    {RuntimeLogReason::kResultPoolExhausted,
     "result_pool_exhausted", RuntimeLogLevel::kWarn},
    {RuntimeLogReason::kCallerResultDropped,
     "caller_result_dropped", RuntimeLogLevel::kWarn},
    {RuntimeLogReason::kOutputQueueAtCapacity,
     "output_queue_at_capacity", RuntimeLogLevel::kWarn},
    {RuntimeLogReason::kSessionStarted,
     "session_started", RuntimeLogLevel::kInfo},
    {RuntimeLogReason::kSessionInterrupted,
     "session_interrupted", RuntimeLogLevel::kWarn},
    {RuntimeLogReason::kImuInitializationCompleted,
     "imu_initialization_completed", RuntimeLogLevel::kInfo},
    {RuntimeLogReason::kNoEffectivePoints,
     "no_effective_points", RuntimeLogLevel::kWarn},
    {RuntimeLogReason::kFrameTimingQuality,
     "frame_timing_quality", RuntimeLogLevel::kDebug},
    {RuntimeLogReason::kMapStatistics,
     "map_statistics", RuntimeLogLevel::kDebug},
    {RuntimeLogReason::kPcdSegmentSaved,
     "pcd_segment_saved", RuntimeLogLevel::kInfo},
    {RuntimeLogReason::kPcdFramePointLimit,
     "pcd_frame_point_limit", RuntimeLogLevel::kError},
    {RuntimeLogReason::kPcdWriteFailed,
     "pcd_write_failed", RuntimeLogLevel::kError},
    {RuntimeLogReason::kRuntimeSinkFailed,
     "runtime_sink_failed", RuntimeLogLevel::kError},
    {RuntimeLogReason::kEventFifoOverflow,
     "event_fifo_overflow", RuntimeLogLevel::kFatal},
    {RuntimeLogReason::kAdapterFault,
     "adapter_fault", RuntimeLogLevel::kFatal},
    {RuntimeLogReason::kCoreTerminalFault,
     "core_terminal_fault", RuntimeLogLevel::kFatal},
    {RuntimeLogReason::kSessionSummary,
     "session_summary", RuntimeLogLevel::kInfo},
    {RuntimeLogReason::kNodeRequestedShutdown,
     "node_requested_shutdown", RuntimeLogLevel::kInfo},
    {RuntimeLogReason::kExternalContextShutdown,
     "external_context_shutdown", RuntimeLogLevel::kWarn},
    {RuntimeLogReason::kShutdownComplete,
     "shutdown_complete", RuntimeLogLevel::kInfo},
}};

// Builds a bounded record with one closed reason and optional numeric context.
RuntimeLogRecord makeRecord(
    RuntimeLogReason reason,
    RuntimeLogSubject subject = RuntimeLogSubject::kNone,
    std::uint64_t code = 0,
    std::uint64_t value = 0,
    std::uint64_t related_value = 0) {
  return {
      runtimeLogDescriptor(reason), subject,
      {code, value, related_value, 0, 0, 0}, {}};
}

}  // namespace

// Returns all manifest descriptors in exact frozen order.
const std::array<RuntimeLogDescriptor, 29>&
allRuntimeLogDescriptors() noexcept {
  return kDescriptors;
}

// Returns the descriptor for one closed reason without string lookup.
const RuntimeLogDescriptor& runtimeLogDescriptor(
    RuntimeLogReason reason) noexcept {
  return kDescriptors[static_cast<std::size_t>(reason)];
}

// Emits one of the four construction-thread fatal records exactly once.
bool emitConstructionLog(
    RuntimeLogSink& sink,
    ConstructionLogFailure failure) noexcept {
  const auto reason = static_cast<RuntimeLogReason>(failure);
  return sink.emit(makeRecord(reason));
}

// Borrows the serial sink for the logger's entire output-thread lifetime.
RuntimeLogger::RuntimeLogger(RuntimeLogSink& sink) noexcept : sink_(sink) {}

// Emits delta warnings and the two per-retained-result debug records.
bool RuntimeLogger::consumeFrame(
    const core::FrameResult& result,
    const FrameLogCounters& counters,
    TimePoint now) noexcept {
  const bool pool_advanced =
      counters.core_outputs.pool_exhausted_frame_results >
      previous_core_outputs_.pool_exhausted_frame_results;
  const bool dropped_advanced =
      counters.result_queue.dropped_oldest_count >
      previous_result_queue_.dropped_oldest_count;
  const bool capacity_advanced =
      counters.result_queue.capacity_reached_session_count >
      previous_result_queue_.capacity_reached_session_count;
  previous_core_outputs_ = counters.core_outputs;
  previous_result_queue_ = counters.result_queue;

  if (pool_advanced && !emitThrottled(
          pool_throttle_, kOneSecond,
          makeRecord(
              RuntimeLogReason::kResultPoolExhausted,
              RuntimeLogSubject::kNone, 0,
              counters.core_outputs.pool_exhausted_frame_results),
          now)) {
    return false;
  }
  if (dropped_advanced && !emitThrottled(
          dropped_throttle_, kOneSecond,
          makeRecord(
              RuntimeLogReason::kCallerResultDropped,
              RuntimeLogSubject::kNone, 0,
              counters.result_queue.dropped_oldest_count),
          now)) {
    return false;
  }
  if (!queue_capacity_emitted_ && capacity_advanced) {
    queue_capacity_emitted_ = true;
    if (!emit(makeRecord(
            RuntimeLogReason::kOutputQueueAtCapacity,
            RuntimeLogSubject::kNone, 0,
            counters.result_queue.high_watermark,
            counters.result_queue.capacity))) {
      return false;
    }
  }
  if (result.statistics.no_effective_point_diagnostic_count != 0U &&
      !emitThrottled(
          no_points_throttle_, kOneSecond,
          makeRecord(
              RuntimeLogReason::kNoEffectivePoints,
              RuntimeLogSubject::kNone, 0,
              result.statistics.no_effective_point_diagnostic_count),
          now)) {
    return false;
  }
  RuntimeLogRecord timing = makeRecord(
      RuntimeLogReason::kFrameTimingQuality,
      RuntimeLogSubject::kNone,
      result.statistics.effective_point_count,
      result.statistics.measurement_callback_count,
      counters.delivery_sequence);
  timing.metrics = {
      result.timings.preprocessing_seconds,
      result.timings.imu_and_downsample_seconds,
      result.timings.matching_seconds,
      result.timings.filter_solve_seconds,
      result.timings.measurement_update_seconds,
      result.timings.total_seconds};
  if (!emit(timing)) {
    return false;
  }
  RuntimeLogRecord map = makeRecord(
      RuntimeLogReason::kMapStatistics,
      RuntimeLogSubject::kNone,
      result.statistics.map_valid_point_count,
      result.statistics.map_total_point_count,
      result.statistics.map_valid_point_count_before_update);
  map.values[3] = result.statistics.map_total_point_count_before_update;
  map.values[4] = result.statistics.inserted_point_count;
  map.values[5] = result.statistics.deleted_point_count;
  map.metrics = {
      static_cast<double>(counters.map_memory.published_nodes),
      static_cast<double>(counters.map_memory.live_nodes),
      static_cast<double>(counters.map_memory.live_nodes_high_water),
      static_cast<double>(counters.map_memory.live_nodes_limit),
      static_cast<double>(
          counters.map_memory.rebuild_log_operations_high_water),
      static_cast<double>(
          counters.map_memory.rebuild_log_operations_limit)};
  return emit(map);
}

// Returns true after the first underlying log-sink failure.
bool RuntimeLogger::failed() const noexcept {
  return sink_failed_;
}

// Emits one record and permanently latches the first log-sink failure.
bool RuntimeLogger::emit(RuntimeLogRecord record) noexcept {
  if (sink_failed_) {
    return false;
  }
  if (sink_.emit(record)) {
    return true;
  }
  sink_failed_ = true;
  return false;
}

// Emits a record only when its output-thread steady-clock key is eligible.
bool RuntimeLogger::emitThrottled(
    ThrottleState& throttle,
    std::chrono::milliseconds period,
    RuntimeLogRecord record,
    TimePoint now) noexcept {
  if (throttle.emitted && now < throttle.next_allowed) {
    return !sink_failed_;
  }
  throttle.emitted = true;
  throttle.next_allowed = now + period;
  return emit(record);
}

// Clears only state marked session_reset=true in the frozen manifest.
void RuntimeLogger::resetSessionState() noexcept {
  adapter_throttles_ = {};
  lidar_core_throttles_ = {};
  imu_core_throttles_ = {};
  overwrite_throttle_ = {};
  pool_throttle_ = {};
  dropped_throttle_ = {};
  no_points_throttle_ = {};
  queue_capacity_emitted_ = false;
  imu_initialized_emitted_ = false;
  session_summary_emitted_ = false;
}

}  // namespace ros2
}  // namespace fast_lio
