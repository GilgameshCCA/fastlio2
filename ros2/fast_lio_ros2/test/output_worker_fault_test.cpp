#include "output_worker_test_support.hpp"

#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <memory>
#include <utility>

namespace {

using fast_lio::core::SessionInterrupted;
using fast_lio::core::SessionInterruptionReason;
using fast_lio::core::SessionStarted;
using fast_lio::core::TerminalFault;
using fast_lio::core::TerminalFaultReason;
using fast_lio::ros2::AdapterFaultReason;
using fast_lio::ros2::AdapterFaultSource;
using fast_lio::ros2::CancellationReason;
using fast_lio::ros2::ConsumerFaultStage;
using fast_lio::ros2::ConsumptionSource;
using fast_lio::ros2::ControlEventSink;
using fast_lio::ros2::LifecycleSink;
using fast_lio::ros2::OutputChannel;
using fast_lio::ros2::OutputWorker;
using fast_lio::ros2::ResultSink;
using fast_lio::ros2::SinkStatus;
using fast_lio::ros2::TerminationKind;
using fast_lio::ros2::test::ScriptedSink;
using fast_lio::ros2::test::kOutputWorkerTestTimeout;
using fast_lio::ros2::test::takePublicLease;

constexpr auto kTimeoutMilliseconds =
    std::chrono::duration_cast<std::chrono::milliseconds>(
        kOutputWorkerTestTimeout);

// Verifies result sink failure masks and releases every later ordered source.
TEST(OutputWorkerFaultTest, ResultFailureAnchorsSourceSequenceAndMasks) {
  auto channel = std::make_shared<OutputChannel>();
  ASSERT_TRUE(channel->enqueueResult(takePublicLease()));
  ASSERT_TRUE(channel->enqueueEvent(SessionStarted{2U}));
  auto sink = std::make_shared<ScriptedSink>();
  sink->failResultAt(ResultSink::kPcdAppendOrSegmentWriteCommit);
  OutputWorker worker(channel, sink);
  ASSERT_TRUE(worker.start());
  ASSERT_TRUE(worker.waitUntilFinished(kTimeoutMilliseconds));
  worker.join();

  const auto terminal = worker.terminalSnapshot();
  ASSERT_TRUE(terminal.primary_cause.has_value());
  EXPECT_EQ(terminal.primary_cause->kind, TerminationKind::kConsumerFault);
  EXPECT_EQ(terminal.primary_cause->source, ConsumptionSource::kResult);
  EXPECT_EQ(terminal.primary_cause->delivery_sequence, 1U);
  EXPECT_EQ(terminal.primary_cause->result_sink,
            ResultSink::kPcdAppendOrSegmentWriteCommit);
  EXPECT_EQ(terminal.completed_sink_mask, 31U);
  EXPECT_EQ(terminal.failed_sink_mask, 32U);
  EXPECT_EQ(terminal.skipped_after_termination_mask, 1984U);
  EXPECT_TRUE(terminal.partial_output);
  EXPECT_TRUE(terminal.consumer_faulted);
  EXPECT_TRUE(terminal.incomplete_sink_side_effect_possible);
  EXPECT_EQ(terminal.released.counts.control_events, 1U);
  EXPECT_FALSE(terminal.success);
}

// Verifies a consumer fault is published before one completion callback.
TEST(OutputWorkerFaultTest, PublishesConsumerFaultBeforeCompletionCallback) {
  auto channel = std::make_shared<OutputChannel>();
  ASSERT_TRUE(channel->enqueueResult(takePublicLease()));
  auto sink = std::make_shared<ScriptedSink>();
  sink->failResultAt(ResultSink::kPcdAppendOrSegmentWriteCommit);
  std::size_t callback_count = 0;
  fast_lio::ros2::TerminalSnapshot observed;
  OutputWorker worker(
      channel,
      sink,
      [&callback_count, &observed](
          const fast_lio::ros2::TerminalSnapshot& terminal) {
        ++callback_count;
        observed = terminal;
      });
  ASSERT_TRUE(worker.start());
  ASSERT_TRUE(worker.waitUntilFinished(kTimeoutMilliseconds));
  worker.join();

  EXPECT_EQ(callback_count, 1U);
  EXPECT_TRUE(observed.finished);
  EXPECT_FALSE(observed.success);
  ASSERT_TRUE(observed.primary_cause.has_value());
  EXPECT_EQ(observed.primary_cause->kind, TerminationKind::kConsumerFault);
}

// Verifies conversion failure has no sink bit or claimed external side effect.
TEST(OutputWorkerFaultTest, ResultConversionFailureSkipsBeforeBitZero) {
  auto channel = std::make_shared<OutputChannel>();
  ASSERT_TRUE(channel->enqueueResult(takePublicLease()));
  ASSERT_TRUE(channel->enqueueEvent(SessionStarted{2U}));
  auto sink = std::make_shared<ScriptedSink>();
  sink->failResultPreparation();
  OutputWorker worker(channel, sink);
  ASSERT_TRUE(worker.start());
  ASSERT_TRUE(worker.waitUntilFinished(kTimeoutMilliseconds));
  worker.join();

  const auto terminal = worker.terminalSnapshot();
  ASSERT_TRUE(terminal.primary_cause.has_value());
  EXPECT_EQ(terminal.primary_cause->stage,
            ConsumerFaultStage::kResultConversion);
  EXPECT_EQ(terminal.completed_sink_mask, 0U);
  EXPECT_EQ(terminal.failed_sink_mask, 0U);
  EXPECT_EQ(terminal.skipped_after_termination_mask, 2047U);
  EXPECT_FALSE(terminal.partial_output);
  EXPECT_FALSE(terminal.incomplete_sink_side_effect_possible);
  EXPECT_EQ(terminal.released.counts.control_events, 1U);
}

// Verifies publish-time node/external cancellation stays distinct from fault.
TEST(OutputWorkerFaultTest, OrderedSinkCancellationKeepsSequenceAndMasks) {
  const std::array<std::pair<SinkStatus, TerminationKind>, 2> cases = {{
      {SinkStatus::kNodeRequestedCancellation,
       TerminationKind::kNodeRequested},
      {SinkStatus::kExternalContextCancellation,
       TerminationKind::kExternalContext}}};
  for (const auto& test_case : cases) {
    auto channel = std::make_shared<OutputChannel>();
    ASSERT_TRUE(channel->enqueueResult(takePublicLease()));
    ASSERT_TRUE(channel->enqueueEvent(SessionStarted{2U}));
    auto sink = std::make_shared<ScriptedSink>();
    sink->cancelResultAt(ResultSink::kTfPublish, test_case.first);
    OutputWorker worker(channel, sink);
    ASSERT_TRUE(worker.start());
    ASSERT_TRUE(worker.waitUntilFinished(kTimeoutMilliseconds));
    worker.join();

    const auto terminal = worker.terminalSnapshot();
    ASSERT_TRUE(terminal.primary_cause.has_value());
    EXPECT_EQ(terminal.primary_cause->kind, test_case.second);
    EXPECT_EQ(terminal.primary_cause->source, ConsumptionSource::kResult);
    EXPECT_EQ(terminal.primary_cause->delivery_sequence, 1U);
    EXPECT_EQ(terminal.completed_sink_mask, 1U);
    EXPECT_EQ(terminal.cancelled_sink_mask, 2U);
    EXPECT_EQ(terminal.skipped_after_termination_mask, 2044U);
    EXPECT_TRUE(terminal.partial_output);
    EXPECT_TRUE(terminal.incomplete_sink_side_effect_possible);
    EXPECT_FALSE(terminal.consumer_faulted);
    EXPECT_TRUE(terminal.success);
    EXPECT_EQ(terminal.released.counts.control_events, 1U);
  }
}

// Verifies a nonterminal event failure uses its sequence and local masks.
TEST(OutputWorkerFaultTest, SessionInterruptedFailureReleasesLaterEvent) {
  auto channel = std::make_shared<OutputChannel>();
  ASSERT_TRUE(channel->enqueueEvent(SessionInterrupted{
      1U, 2U, SessionInterruptionReason::kExternalInputLoss}));
  ASSERT_TRUE(channel->enqueueEvent(SessionStarted{2U}));
  auto sink = std::make_shared<ScriptedSink>();
  sink->failEventAt(ControlEventSink::kRuntimeFilesFlush);
  OutputWorker worker(channel, sink);
  ASSERT_TRUE(worker.start());
  ASSERT_TRUE(worker.waitUntilFinished(kTimeoutMilliseconds));
  worker.join();

  const auto terminal = worker.terminalSnapshot();
  ASSERT_TRUE(terminal.primary_cause.has_value());
  EXPECT_EQ(terminal.primary_cause->source, ConsumptionSource::kControlEvent);
  EXPECT_EQ(terminal.primary_cause->delivery_sequence, 1U);
  EXPECT_EQ(terminal.primary_cause->event_sink,
            ControlEventSink::kRuntimeFilesFlush);
  EXPECT_EQ(terminal.completed_sink_mask, 1U);
  EXPECT_EQ(terminal.failed_sink_mask, 2U);
  EXPECT_EQ(terminal.skipped_after_termination_mask, 12U);
  EXPECT_EQ(terminal.released.counts.control_events, 1U);
}

// Verifies producer-fault log failure remains secondary to the source fault.
TEST(OutputWorkerFaultTest, AdapterFaultRemainsPrimaryWhenItsSinkFails) {
  auto channel = std::make_shared<OutputChannel>();
  ASSERT_TRUE(channel->reportAdapterFault(
      AdapterFaultReason::kAdapterFault,
      AdapterFaultSource::kResultCallback));
  auto sink = std::make_shared<ScriptedSink>();
  sink->failAdapterFaultSink();
  OutputWorker worker(channel, sink);
  ASSERT_TRUE(worker.start());
  ASSERT_TRUE(worker.waitUntilFinished(kTimeoutMilliseconds));
  worker.join();

  const auto terminal = worker.terminalSnapshot();
  ASSERT_TRUE(terminal.primary_cause.has_value());
  ASSERT_TRUE(terminal.secondary_cause.has_value());
  EXPECT_EQ(terminal.primary_cause->kind, TerminationKind::kAdapterFault);
  EXPECT_EQ(terminal.primary_cause->delivery_sequence, 1U);
  EXPECT_EQ(terminal.secondary_cause->kind, TerminationKind::kConsumerFault);
  EXPECT_EQ(terminal.secondary_cause->stage,
            ConsumerFaultStage::kProducerFaultSink);
  EXPECT_TRUE(terminal.consumer_faulted);
  EXPECT_EQ(sink->recordCount(), 1U);
}

// Verifies first diagnostic failure freezes W=none and releases arrivals.
TEST(OutputWorkerFaultTest, DiagnosticFailureWithNoWatermarkReleasesAll) {
  auto channel = std::make_shared<OutputChannel>();
  auto sink = std::make_shared<ScriptedSink>();
  sink->blockFirstDiagnostic();
  sink->failDiagnosticSink();
  OutputWorker worker(channel, sink);
  ASSERT_TRUE(worker.start());
  ASSERT_TRUE(sink->waitForDiagnosticCalls(1U));
  ASSERT_TRUE(channel->enqueueResult(takePublicLease()));
  ASSERT_TRUE(channel->enqueueEvent(SessionStarted{1U}));
  sink->releaseDiagnostic();
  ASSERT_TRUE(worker.waitUntilFinished(kTimeoutMilliseconds));
  worker.join();

  const auto terminal = worker.terminalSnapshot();
  ASSERT_TRUE(terminal.primary_cause.has_value());
  EXPECT_EQ(terminal.primary_cause->kind, TerminationKind::kConsumerFault);
  EXPECT_EQ(terminal.primary_cause->source,
            ConsumptionSource::kInputDiagnostics);
  EXPECT_FALSE(terminal.primary_cause->delivery_watermark.has_value());
  EXPECT_EQ(terminal.released.counts.results, 1U);
  EXPECT_EQ(terminal.released.counts.control_events, 1U);
  EXPECT_EQ(terminal.fully_consumed_count, 0U);
}

// Verifies a fault accepted during diagnostic processing remains primary.
TEST(OutputWorkerFaultTest, AcceptedTerminalFaultSurvivesDiagnosticRelease) {
  auto channel = std::make_shared<OutputChannel>();
  auto sink = std::make_shared<ScriptedSink>();
  sink->blockFirstDiagnostic();
  sink->failDiagnosticSink();
  OutputWorker worker(channel, sink);
  ASSERT_TRUE(worker.start());
  ASSERT_TRUE(sink->waitForDiagnosticCalls(1U));
  ASSERT_TRUE(channel->enqueueEvent(
      TerminalFault{9U, TerminalFaultReason::kMapCommit}));
  sink->releaseDiagnostic();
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
  EXPECT_TRUE(terminal.primary_cause->released_without_sink);
  EXPECT_EQ(terminal.secondary_cause->kind,
            TerminationKind::kConsumerFault);
  ASSERT_TRUE(terminal.released.terminal_fault.has_value());
}

// Verifies completed watermark and accepted producer fault both survive.
TEST(OutputWorkerFaultTest, DiagnosticFailurePreservesWatermarkAndFault) {
  auto channel = std::make_shared<OutputChannel>();
  ASSERT_TRUE(channel->enqueueEvent(SessionStarted{1U}));
  auto sink = std::make_shared<ScriptedSink>();
  sink->blockFirstDiagnostic();
  sink->failDiagnosticSink();
  OutputWorker worker(channel, sink);
  ASSERT_TRUE(worker.start());
  ASSERT_TRUE(sink->waitForDiagnosticCalls(1U));
  ASSERT_TRUE(channel->reportAdapterFault(
      AdapterFaultReason::kAdapterFault,
      AdapterFaultSource::kResultCallback));
  sink->releaseDiagnostic();
  ASSERT_TRUE(worker.waitUntilFinished(kTimeoutMilliseconds));
  worker.join();

  const auto terminal = worker.terminalSnapshot();
  ASSERT_TRUE(terminal.primary_cause.has_value());
  ASSERT_TRUE(terminal.secondary_cause.has_value());
  EXPECT_EQ(terminal.last_completed_delivery_sequence, 1U);
  EXPECT_EQ(terminal.primary_cause->kind, TerminationKind::kAdapterFault);
  EXPECT_EQ(terminal.primary_cause->delivery_sequence, 2U);
  EXPECT_TRUE(terminal.primary_cause->released_without_sink);
  EXPECT_EQ(terminal.secondary_cause->source,
            ConsumptionSource::kInputDiagnostics);
  EXPECT_EQ(terminal.secondary_cause->delivery_watermark, 1U);
  EXPECT_EQ(terminal.released.counts.producer_faults, 1U);
}

// Verifies lifecycle cancellation cannot hide an already accepted core fault.
TEST(OutputWorkerFaultTest, CancellationPreservesAcceptedFaultAsPrimary) {
  auto channel = std::make_shared<OutputChannel>();
  auto sink = std::make_shared<ScriptedSink>();
  sink->blockFirstDiagnostic();
  OutputWorker worker(channel, sink);
  ASSERT_TRUE(worker.start());
  ASSERT_TRUE(sink->waitForDiagnosticCalls(1U));
  ASSERT_TRUE(channel->enqueueEvent(
      TerminalFault{4U, TerminalFaultReason::kInternalInvariant}));
  ASSERT_TRUE(worker.requestCancellation(CancellationReason::kNodeRequested));
  sink->releaseDiagnostic();
  ASSERT_TRUE(worker.waitUntilFinished(kTimeoutMilliseconds));
  worker.join();

  const auto terminal = worker.terminalSnapshot();
  ASSERT_TRUE(terminal.primary_cause.has_value());
  ASSERT_TRUE(terminal.secondary_cause.has_value());
  EXPECT_EQ(terminal.primary_cause->kind,
            TerminationKind::kCoreTerminalFault);
  EXPECT_TRUE(terminal.primary_cause->released_without_sink);
  EXPECT_EQ(terminal.secondary_cause->kind,
            TerminationKind::kNodeRequested);
  EXPECT_FALSE(terminal.success);
}

// Verifies final flush failure is a lifecycle consumer fault at W=none.
TEST(OutputWorkerFaultTest, LifecycleFinalFlushFailureIsNotSuccessful) {
  auto channel = std::make_shared<OutputChannel>();
  auto sink = std::make_shared<ScriptedSink>();
  sink->failLifecycleAt(LifecycleSink::kRuntimeFilesFinalFlush);
  OutputWorker worker(channel, sink);
  ASSERT_TRUE(worker.start());
  worker.closeAndJoin();

  const auto terminal = worker.terminalSnapshot();
  ASSERT_TRUE(terminal.primary_cause.has_value());
  EXPECT_EQ(terminal.primary_cause->kind, TerminationKind::kConsumerFault);
  EXPECT_EQ(terminal.primary_cause->source, ConsumptionSource::kLifecycle);
  EXPECT_FALSE(terminal.primary_cause->delivery_watermark.has_value());
  EXPECT_EQ(terminal.completed_sink_mask, 1U);
  EXPECT_EQ(terminal.failed_sink_mask, 2U);
  EXPECT_EQ(terminal.skipped_after_termination_mask, 4U);
  EXPECT_TRUE(terminal.incomplete_sink_side_effect_possible);
  EXPECT_FALSE(terminal.success);
}

}  // namespace
