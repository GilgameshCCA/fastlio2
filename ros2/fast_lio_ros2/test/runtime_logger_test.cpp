#include "runtime_logger_test_support.hpp"

#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <memory>
#include <string>
#include <utility>

#include "output_worker_test_support.hpp"
#include "runtime_output.hpp"

namespace {

using fast_lio::core::ImuInitializationCompleted;
using fast_lio::core::InputStatus;
using fast_lio::core::SessionInterrupted;
using fast_lio::core::SessionInterruptionReason;
using fast_lio::core::SessionStarted;
using fast_lio::core::TerminalFault;
using fast_lio::core::TerminalFaultReason;
using fast_lio::ros2::AdapterFaultReason;
using fast_lio::ros2::AdapterFaultSource;
using fast_lio::ros2::CancellationReason;
using fast_lio::ros2::ConstructionLogFailure;
using fast_lio::ros2::ConsumerFaultStage;
using fast_lio::ros2::ConsumptionSource;
using fast_lio::ros2::FrameLogCounters;
using fast_lio::ros2::InputDiagnosticsSnapshot;
using fast_lio::ros2::Mid360ConversionStatus;
using fast_lio::ros2::OutputChannel;
using fast_lio::ros2::OutputWorker;
using fast_lio::ros2::ResultSink;
using fast_lio::ros2::RuntimeLogLevel;
using fast_lio::ros2::RuntimeLogReason;
using fast_lio::ros2::RuntimeLogSubject;
using fast_lio::ros2::RuntimeLogger;
using fast_lio::ros2::RuntimeOutputStatus;
using fast_lio::ros2::TerminationKind;
using fast_lio::ros2::allRuntimeLogDescriptors;
using fast_lio::ros2::emitConstructionLog;
using fast_lio::ros2::test::RecordingLogSink;
using fast_lio::ros2::test::RuntimeLoggingWorkerSink;
using fast_lio::ros2::test::kOutputWorkerTestTimeout;
using fast_lio::ros2::test::takePublicLease;

constexpr auto kTimeoutMilliseconds =
    std::chrono::duration_cast<std::chrono::milliseconds>(
        kOutputWorkerTestTimeout);

// Returns one descriptor reason from a deterministic sink attempt.
RuntimeLogReason reasonAt(
    const RecordingLogSink& sink,
    std::size_t index) {
  return sink.attempt(index).descriptor.reason;
}

// Freezes every stable token and level in manifest order.
TEST(RuntimeLoggerTest, ExposesExactlyTheFrozenReasonAndLevelSet) {
  const std::array<std::pair<const char*, RuntimeLogLevel>, 29> expected = {{
      {"configuration_invalid", RuntimeLogLevel::kFatal},
      {"pcd_interval_out_of_range", RuntimeLogLevel::kFatal},
      {"output_directory_failed", RuntimeLogLevel::kFatal},
      {"core_start_failed", RuntimeLogLevel::kFatal},
      {"startup_complete", RuntimeLogLevel::kInfo},
      {"dds_loss_unknown", RuntimeLogLevel::kInfo},
      {"input_adapter_rejected", RuntimeLogLevel::kWarn},
      {"core_input_not_accepted", RuntimeLogLevel::kWarn},
      {"input_reason_overwritten", RuntimeLogLevel::kWarn},
      {"result_pool_exhausted", RuntimeLogLevel::kWarn},
      {"caller_result_dropped", RuntimeLogLevel::kWarn},
      {"output_queue_at_capacity", RuntimeLogLevel::kWarn},
      {"session_started", RuntimeLogLevel::kInfo},
      {"session_interrupted", RuntimeLogLevel::kWarn},
      {"imu_initialization_completed", RuntimeLogLevel::kInfo},
      {"no_effective_points", RuntimeLogLevel::kWarn},
      {"frame_timing_quality", RuntimeLogLevel::kDebug},
      {"map_statistics", RuntimeLogLevel::kDebug},
      {"pcd_segment_saved", RuntimeLogLevel::kInfo},
      {"pcd_frame_point_limit", RuntimeLogLevel::kError},
      {"pcd_write_failed", RuntimeLogLevel::kError},
      {"runtime_sink_failed", RuntimeLogLevel::kError},
      {"event_fifo_overflow", RuntimeLogLevel::kFatal},
      {"adapter_fault", RuntimeLogLevel::kFatal},
      {"core_terminal_fault", RuntimeLogLevel::kFatal},
      {"session_summary", RuntimeLogLevel::kInfo},
      {"node_requested_shutdown", RuntimeLogLevel::kInfo},
      {"external_context_shutdown", RuntimeLogLevel::kWarn},
      {"shutdown_complete", RuntimeLogLevel::kInfo},
  }};
  const auto& actual = allRuntimeLogDescriptors();
  ASSERT_EQ(actual.size(), expected.size());
  for (std::size_t index = 0; index < expected.size(); ++index) {
    EXPECT_EQ(actual[index].reason, static_cast<RuntimeLogReason>(index));
    EXPECT_EQ(std::string(actual[index].token), expected[index].first);
    EXPECT_EQ(actual[index].level, expected[index].second);
  }
}

// Verifies the only four construction-thread logs are fatal and typed.
TEST(RuntimeLoggerTest, EmitsOnlyTheFrozenConstructionFailures) {
  RecordingLogSink sink;
  for (std::size_t index = 0; index < 4U; ++index) {
    EXPECT_TRUE(emitConstructionLog(
        sink, static_cast<ConstructionLogFailure>(index)));
  }
  ASSERT_EQ(sink.attemptCount(), 4U);
  for (std::size_t index = 0; index < 4U; ++index) {
    EXPECT_EQ(sink.attempt(index).descriptor.level, RuntimeLogLevel::kFatal);
    EXPECT_EQ(reasonAt(sink, index), static_cast<RuntimeLogReason>(index));
  }
}

// Verifies typed diagnostic deltas, steady throttles, and session reset.
TEST(RuntimeLoggerTest, MapsDiagnosticDeltasWithFrozenThrottleKeys) {
  RecordingLogSink sink;
  RuntimeLogger logger(sink);
  const RuntimeLogger::TimePoint start{};
  InputDiagnosticsSnapshot snapshot;
  snapshot.lidar_adapter_counts[1] = 1U;
  snapshot.imu_adapter_counts[2] = 1U;
  snapshot.lidar_core_status_counts[1] = 1U;
  snapshot.imu_core_status_counts[2] = 1U;
  snapshot.overwritten_reason_count = 1U;
  ASSERT_TRUE(logger.consumeDiagnostics(snapshot, start));
  ASSERT_EQ(sink.attemptCount(), 8U);
  EXPECT_EQ(reasonAt(sink, 0U), RuntimeLogReason::kStartupComplete);
  EXPECT_EQ(reasonAt(sink, 1U), RuntimeLogReason::kDdsLossUnknown);
  EXPECT_EQ(sink.attempt(1U).subject, RuntimeLogSubject::kLidar);
  EXPECT_EQ(reasonAt(sink, 2U), RuntimeLogReason::kDdsLossUnknown);
  EXPECT_EQ(sink.attempt(2U).subject, RuntimeLogSubject::kImu);

  InputDiagnosticsSnapshot suppressed = snapshot;
  ++suppressed.lidar_adapter_counts[1];
  ++suppressed.imu_adapter_counts[2];
  ++suppressed.lidar_core_status_counts[1];
  ++suppressed.imu_core_status_counts[2];
  ++suppressed.overwritten_reason_count;
  ASSERT_TRUE(logger.consumeDiagnostics(
      suppressed, start + std::chrono::milliseconds(500)));
  EXPECT_EQ(sink.attemptCount(), 8U);

  InputDiagnosticsSnapshot one_second = suppressed;
  ++one_second.lidar_adapter_counts[1];
  ++one_second.imu_adapter_counts[2];
  ++one_second.lidar_core_status_counts[1];
  ++one_second.imu_core_status_counts[2];
  ASSERT_TRUE(logger.consumeDiagnostics(
      one_second, start + std::chrono::milliseconds(1000)));
  EXPECT_EQ(sink.attemptCount(), 12U);

  InputDiagnosticsSnapshot five_seconds = one_second;
  ++five_seconds.overwritten_reason_count;
  ASSERT_TRUE(logger.consumeDiagnostics(
      five_seconds, start + std::chrono::milliseconds(5000)));
  EXPECT_EQ(sink.attemptCount(), 13U);

  ASSERT_TRUE(logger.consumeSessionStarted(SessionStarted{2U}));
  InputDiagnosticsSnapshot reset = five_seconds;
  ++reset.lidar_adapter_counts[1];
  ++reset.imu_adapter_counts[2];
  ++reset.lidar_core_status_counts[1];
  ++reset.imu_core_status_counts[2];
  ++reset.overwritten_reason_count;
  ASSERT_TRUE(logger.consumeDiagnostics(
      reset, start + std::chrono::milliseconds(5000)));
  EXPECT_EQ(sink.attemptCount(), 19U);
}

// Verifies frame warnings use cumulative sources and debug logs use the result.
TEST(RuntimeLoggerTest, MapsFrameCountersStatisticsAndSessionGates) {
  RecordingLogSink sink;
  RuntimeLogger logger(sink);
  ASSERT_TRUE(logger.consumeSessionStarted(SessionStarted{4U}));
  fast_lio::core::FrameResult result;
  result.session_id = 4U;
  result.statistics.no_effective_point_diagnostic_count = 1U;
  result.statistics.effective_point_count = 2U;
  result.statistics.measurement_callback_count = 3U;
  result.statistics.map_valid_point_count = 4U;
  result.statistics.map_total_point_count = 5U;
  result.statistics.map_valid_point_count_before_update = 3U;
  result.statistics.map_total_point_count_before_update = 6U;
  result.statistics.inserted_point_count = 6U;
  result.statistics.deleted_point_count = 7U;
  result.timings.preprocessing_seconds = 0.01;
  result.timings.imu_and_downsample_seconds = 0.02;
  result.timings.matching_seconds = 0.03;
  result.timings.filter_solve_seconds = 0.04;
  result.timings.measurement_update_seconds = 0.05;
  result.timings.total_seconds = 0.06;
  FrameLogCounters counters;
  counters.core_outputs.pool_exhausted_frame_results = 1U;
  counters.result_queue.capacity = OutputChannel::kResultCapacity;
  counters.result_queue.high_watermark = OutputChannel::kResultCapacity;
  counters.result_queue.capacity_reached_session_count = 1U;
  counters.result_queue.dropped_oldest_count = 1U;
  counters.delivery_sequence = 7U;
  counters.map_memory.published_nodes = 101U;
  counters.map_memory.live_nodes = 102U;
  counters.map_memory.live_nodes_high_water = 103U;
  counters.map_memory.live_nodes_limit = 104U;
  counters.map_memory.rebuild_log_operations_high_water = 105U;
  counters.map_memory.rebuild_log_operations_limit = 106U;
  const RuntimeLogger::TimePoint start{};
  ASSERT_TRUE(logger.consumeFrame(result, counters, start));
  ASSERT_EQ(sink.attemptCount(), 7U);
  EXPECT_EQ(reasonAt(sink, 1U), RuntimeLogReason::kResultPoolExhausted);
  EXPECT_EQ(reasonAt(sink, 2U), RuntimeLogReason::kCallerResultDropped);
  EXPECT_EQ(reasonAt(sink, 3U), RuntimeLogReason::kOutputQueueAtCapacity);
  EXPECT_EQ(reasonAt(sink, 4U), RuntimeLogReason::kNoEffectivePoints);
  EXPECT_EQ(reasonAt(sink, 5U), RuntimeLogReason::kFrameTimingQuality);
  EXPECT_EQ(sink.attempt(5U).values[2], 7U);
  EXPECT_DOUBLE_EQ(sink.attempt(5U).metrics[5], 0.06);
  EXPECT_EQ(reasonAt(sink, 6U), RuntimeLogReason::kMapStatistics);
  EXPECT_EQ(sink.attempt(6U).values[3], 6U);
  EXPECT_EQ(sink.attempt(6U).values[5], 7U);
  EXPECT_DOUBLE_EQ(sink.attempt(6U).metrics[0], 101.0);
  EXPECT_DOUBLE_EQ(sink.attempt(6U).metrics[1], 102.0);
  EXPECT_DOUBLE_EQ(sink.attempt(6U).metrics[2], 103.0);
  EXPECT_DOUBLE_EQ(sink.attempt(6U).metrics[3], 104.0);
  EXPECT_DOUBLE_EQ(sink.attempt(6U).metrics[4], 105.0);
  EXPECT_DOUBLE_EQ(sink.attempt(6U).metrics[5], 106.0);

  ++counters.core_outputs.pool_exhausted_frame_results;
  ++counters.result_queue.dropped_oldest_count;
  ++counters.delivery_sequence;
  ASSERT_TRUE(logger.consumeFrame(
      result, counters, start + std::chrono::milliseconds(500)));
  ASSERT_EQ(sink.attemptCount(), 9U);
  EXPECT_EQ(reasonAt(sink, 7U), RuntimeLogReason::kFrameTimingQuality);
  EXPECT_EQ(reasonAt(sink, 8U), RuntimeLogReason::kMapStatistics);
}

// Verifies typed event, PCD, error, cancellation, and shutdown mappings.
TEST(RuntimeLoggerTest, MapsEveryNonDiagnosticRuntimeTrigger) {
  RecordingLogSink sink;
  RuntimeLogger logger(sink);
  ASSERT_TRUE(logger.consumeSessionStarted(SessionStarted{9U}));
  ASSERT_TRUE(logger.consumeImuInitialization(
      ImuInitializationCompleted{9U, 2.0}));
  ASSERT_TRUE(logger.consumeImuInitialization(
      ImuInitializationCompleted{9U, 3.0}));
  ASSERT_TRUE(logger.consumePcdSegmentSaved(3U));
  ASSERT_TRUE(logger.consumeSessionInterrupted(SessionInterrupted{
      9U, 10U, SessionInterruptionReason::kExternalInputLoss}));
  ASSERT_EQ(sink.attemptCount(), 5U);
  EXPECT_EQ(reasonAt(sink, 3U), RuntimeLogReason::kSessionInterrupted);
  EXPECT_EQ(reasonAt(sink, 4U), RuntimeLogReason::kSessionSummary);

  RecordingLogSink pcd_limit_sink;
  RuntimeLogger pcd_limit_logger(pcd_limit_sink);
  EXPECT_TRUE(pcd_limit_logger.consumePcdFailure(
      RuntimeOutputStatus::kPcdFramePointLimit));
  EXPECT_EQ(reasonAt(pcd_limit_sink, 0U),
            RuntimeLogReason::kPcdFramePointLimit);

  RecordingLogSink pcd_write_sink;
  RuntimeLogger pcd_write_logger(pcd_write_sink);
  EXPECT_TRUE(pcd_write_logger.consumePcdFailure(
      RuntimeOutputStatus::kPcdWriteFailed));
  EXPECT_EQ(reasonAt(pcd_write_sink, 0U), RuntimeLogReason::kPcdWriteFailed);

  RecordingLogSink runtime_sink;
  RuntimeLogger runtime_logger(runtime_sink);
  EXPECT_TRUE(runtime_logger.consumeRuntimeSinkFailure(6U));
  EXPECT_EQ(reasonAt(runtime_sink, 0U), RuntimeLogReason::kRuntimeSinkFailed);

  RecordingLogSink event_overflow_sink;
  RuntimeLogger event_overflow_logger(event_overflow_sink);
  EXPECT_TRUE(event_overflow_logger.consumeAdapterFault(
      {11U, AdapterFaultReason::kEventFifoOverflow,
       AdapterFaultSource::kControlEventCallback}));
  EXPECT_EQ(reasonAt(event_overflow_sink, 0U),
            RuntimeLogReason::kEventFifoOverflow);

  RecordingLogSink adapter_sink;
  RuntimeLogger adapter_logger(adapter_sink);
  EXPECT_TRUE(adapter_logger.consumeAdapterFault(
      {12U, AdapterFaultReason::kAdapterFault,
       AdapterFaultSource::kResultCallback}));
  EXPECT_EQ(reasonAt(adapter_sink, 0U), RuntimeLogReason::kAdapterFault);

  RecordingLogSink core_sink;
  RuntimeLogger core_logger(core_sink);
  EXPECT_TRUE(core_logger.consumeTerminalFault(
      TerminalFault{9U, TerminalFaultReason::kMapCommit}));
  EXPECT_EQ(reasonAt(core_sink, 0U), RuntimeLogReason::kCoreTerminalFault);

  RecordingLogSink node_sink;
  RuntimeLogger node_logger(node_sink);
  EXPECT_TRUE(node_logger.consumeCancellation(
      CancellationReason::kNodeRequested));
  EXPECT_EQ(reasonAt(node_sink, 0U),
            RuntimeLogReason::kNodeRequestedShutdown);

  RecordingLogSink external_sink;
  RuntimeLogger external_logger(external_sink);
  EXPECT_TRUE(external_logger.consumeCancellation(
      CancellationReason::kExternalContext));
  EXPECT_EQ(reasonAt(external_sink, 0U),
            RuntimeLogReason::kExternalContextShutdown);

  RecordingLogSink shutdown_sink;
  RuntimeLogger shutdown_logger(shutdown_sink);
  ASSERT_TRUE(shutdown_logger.consumeSessionStarted(SessionStarted{3U}));
  ASSERT_TRUE(shutdown_logger.consumeShutdownComplete());
  ASSERT_EQ(shutdown_sink.attemptCount(), 3U);
  EXPECT_EQ(reasonAt(shutdown_sink, 1U), RuntimeLogReason::kSessionSummary);
  EXPECT_EQ(reasonAt(shutdown_sink, 2U), RuntimeLogReason::kShutdownComplete);
}

// Verifies one frame-log failure anchors the retained result sequence.
TEST(RuntimeLoggerWorkerTest, ResultLogFailureIsOneOrderedConsumerFault) {
  auto channel = std::make_shared<OutputChannel>();
  ASSERT_TRUE(channel->enqueueResult(takePublicLease()));
  RecordingLogSink log_sink;
  log_sink.failAt(RuntimeLogReason::kFrameTimingQuality);
  auto sink = std::make_shared<RuntimeLoggingWorkerSink>(log_sink);
  OutputWorker worker(channel, sink);
  ASSERT_TRUE(worker.start());
  ASSERT_TRUE(worker.waitUntilFinished(kTimeoutMilliseconds));
  worker.join();

  const auto terminal = worker.terminalSnapshot();
  ASSERT_TRUE(terminal.primary_cause.has_value());
  EXPECT_EQ(terminal.primary_cause->kind, TerminationKind::kConsumerFault);
  EXPECT_EQ(terminal.primary_cause->source, ConsumptionSource::kResult);
  EXPECT_EQ(terminal.primary_cause->delivery_sequence, 1U);
  EXPECT_EQ(terminal.primary_cause->result_sink, ResultSink::kFrameLog);
  EXPECT_EQ(terminal.failed_sink_mask, std::uint64_t{1U} << 10U);
  EXPECT_TRUE(terminal.incomplete_sink_side_effect_possible);
  EXPECT_EQ(log_sink.attemptCount(), 1U);
}

// Verifies a control fault remains primary when its own log sink fails.
TEST(RuntimeLoggerWorkerTest, CoreFaultReasonSurvivesItsLogFailure) {
  auto channel = std::make_shared<OutputChannel>();
  ASSERT_TRUE(channel->enqueueEvent(
      TerminalFault{5U, TerminalFaultReason::kMapCommit}));
  RecordingLogSink log_sink;
  log_sink.failAt(RuntimeLogReason::kCoreTerminalFault);
  auto sink = std::make_shared<RuntimeLoggingWorkerSink>(log_sink);
  OutputWorker worker(channel, sink);
  ASSERT_TRUE(worker.start());
  ASSERT_TRUE(worker.waitUntilFinished(kTimeoutMilliseconds));
  worker.join();

  const auto terminal = worker.terminalSnapshot();
  ASSERT_TRUE(terminal.primary_cause.has_value());
  ASSERT_TRUE(terminal.secondary_cause.has_value());
  EXPECT_EQ(terminal.primary_cause->kind,
            TerminationKind::kCoreTerminalFault);
  EXPECT_EQ(terminal.primary_cause->delivery_sequence, 1U);
  EXPECT_EQ(terminal.primary_cause->core_fault_reason,
            TerminalFaultReason::kMapCommit);
  EXPECT_EQ(terminal.secondary_cause->stage,
            ConsumerFaultStage::kControlEventSink);
  EXPECT_TRUE(terminal.incomplete_sink_side_effect_possible);
  EXPECT_EQ(log_sink.attemptCount(), 1U);
}

// Verifies a producer fault remains primary when its fatal log cannot persist.
TEST(RuntimeLoggerWorkerTest, AdapterFaultReasonSurvivesItsLogFailure) {
  auto channel = std::make_shared<OutputChannel>();
  ASSERT_TRUE(channel->reportAdapterFault(
      AdapterFaultReason::kAdapterFault,
      AdapterFaultSource::kResultCallback));
  RecordingLogSink log_sink;
  log_sink.failAt(RuntimeLogReason::kAdapterFault);
  auto sink = std::make_shared<RuntimeLoggingWorkerSink>(log_sink);
  OutputWorker worker(channel, sink);
  ASSERT_TRUE(worker.start());
  ASSERT_TRUE(worker.waitUntilFinished(kTimeoutMilliseconds));
  worker.join();

  const auto terminal = worker.terminalSnapshot();
  ASSERT_TRUE(terminal.primary_cause.has_value());
  ASSERT_TRUE(terminal.secondary_cause.has_value());
  EXPECT_EQ(terminal.primary_cause->kind, TerminationKind::kAdapterFault);
  EXPECT_EQ(terminal.primary_cause->delivery_sequence, 1U);
  EXPECT_EQ(terminal.primary_cause->adapter_fault_reason,
            AdapterFaultReason::kAdapterFault);
  EXPECT_EQ(terminal.secondary_cause->stage,
            ConsumerFaultStage::kProducerFaultSink);
  EXPECT_TRUE(terminal.incomplete_sink_side_effect_possible);
  EXPECT_EQ(log_sink.attemptCount(), 1U);
}

// Verifies accepted ordered fault wins over an in-flight diagnostic log fault.
TEST(RuntimeLoggerWorkerTest, DiagnosticLogFailurePreservesAcceptedFault) {
  auto channel = std::make_shared<OutputChannel>();
  RecordingLogSink log_sink;
  log_sink.failAt(RuntimeLogReason::kStartupComplete, true);
  auto sink = std::make_shared<RuntimeLoggingWorkerSink>(log_sink);
  OutputWorker worker(channel, sink);
  ASSERT_TRUE(worker.start());
  ASSERT_TRUE(log_sink.waitForAttempts(1U));
  ASSERT_TRUE(channel->updateLidarDiagnostics(
      Mid360ConversionStatus::kAccepted, InputStatus::kAccepted));
  ASSERT_TRUE(channel->enqueueEvent(
      TerminalFault{8U, TerminalFaultReason::kInternalInvariant}));
  log_sink.releaseFailure();
  ASSERT_TRUE(worker.waitUntilFinished(kTimeoutMilliseconds));
  worker.join();

  const auto terminal = worker.terminalSnapshot();
  ASSERT_TRUE(terminal.primary_cause.has_value());
  ASSERT_TRUE(terminal.secondary_cause.has_value());
  EXPECT_EQ(terminal.primary_cause->kind,
            TerminationKind::kCoreTerminalFault);
  EXPECT_TRUE(terminal.primary_cause->released_without_sink);
  EXPECT_EQ(terminal.primary_cause->delivery_sequence, 1U);
  EXPECT_EQ(terminal.secondary_cause->source,
            ConsumptionSource::kInputDiagnostics);
  EXPECT_FALSE(terminal.secondary_cause->delivery_watermark.has_value());
  EXPECT_TRUE(terminal.incomplete_sink_side_effect_possible);
  EXPECT_TRUE(terminal.released.diagnostics.dirty);
  EXPECT_EQ(log_sink.attemptCount(), 1U);
}

// Verifies cancellation log failure is secondary and never recursively logged.
TEST(RuntimeLoggerWorkerTest, CancellationLogFailureKeepsCancellationPrimary) {
  auto channel = std::make_shared<OutputChannel>();
  RecordingLogSink log_sink;
  log_sink.failAt(RuntimeLogReason::kNodeRequestedShutdown);
  auto sink = std::make_shared<RuntimeLoggingWorkerSink>(log_sink);
  OutputWorker worker(channel, sink);
  ASSERT_TRUE(worker.start());
  ASSERT_TRUE(log_sink.waitForAttempts(3U));
  ASSERT_TRUE(worker.requestCancellation(CancellationReason::kNodeRequested));
  ASSERT_TRUE(worker.waitUntilFinished(kTimeoutMilliseconds));
  worker.join();

  const auto terminal = worker.terminalSnapshot();
  ASSERT_TRUE(terminal.primary_cause.has_value());
  ASSERT_TRUE(terminal.secondary_cause.has_value());
  EXPECT_EQ(terminal.primary_cause->kind, TerminationKind::kNodeRequested);
  EXPECT_EQ(terminal.secondary_cause->kind, TerminationKind::kConsumerFault);
  EXPECT_EQ(terminal.secondary_cause->stage,
            ConsumerFaultStage::kCancellationSink);
  EXPECT_TRUE(terminal.consumer_faulted);
  EXPECT_TRUE(terminal.incomplete_sink_side_effect_possible);
  EXPECT_FALSE(terminal.success);
  EXPECT_EQ(log_sink.attemptCount(), 4U);
}

// Verifies a failed logger never retries or reports its own sink failure.
TEST(RuntimeLoggerTest, LogSinkFailureLatchesWithoutRecursionOrRetry) {
  RecordingLogSink sink;
  sink.failAt(RuntimeLogReason::kRuntimeSinkFailed);
  RuntimeLogger logger(sink);
  EXPECT_FALSE(logger.consumeRuntimeSinkFailure(7U));
  EXPECT_TRUE(logger.failed());
  EXPECT_FALSE(logger.consumeRuntimeSinkFailure(8U));
  EXPECT_FALSE(logger.consumeShutdownComplete());
  EXPECT_EQ(sink.attemptCount(), 1U);
}

}  // namespace
