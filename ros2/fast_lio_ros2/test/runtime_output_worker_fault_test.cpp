#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <memory>

#include "output_worker_test_support.hpp"
#include "runtime_output_test_support.hpp"

namespace fast_lio {
namespace ros2 {
namespace test {
namespace {

constexpr auto kTimeoutMilliseconds =
    std::chrono::duration_cast<std::chrono::milliseconds>(
        kOutputWorkerTestTimeout);

// Starts one worker and waits for its terminal failure snapshot.
TerminalSnapshot waitForTerminal(
    OutputWorker& worker) {
  EXPECT_TRUE(worker.start());
  EXPECT_TRUE(worker.waitUntilFinished(kTimeoutMilliseconds));
  worker.join();
  return worker.terminalSnapshot();
}

TEST(RuntimeOutputWorkerFaultTest,
     ResultWriteFailureTruncatesLaterSourcesAndReleasesLeases) {
  TemporaryOutputRoot root;
  auto files = std::make_shared<MemoryFileFactory>();
  auto runtime = makeRuntimeOutput(
      root.path(), files, false, false, false, 50);
  auto sink = std::make_shared<RuntimeOutputWorkerSink>(
      std::move(runtime), ResultMessageSelection{true, true, true});
  auto channel = std::make_shared<OutputChannel>();
  ASSERT_TRUE(channel->enqueueEvent(core::SessionStarted{1U}));
  ASSERT_TRUE(channel->enqueueResult(takePublicLease()));
  ASSERT_TRUE(channel->enqueueResult(takePublicLease()));
  files->failNextWrite();

  OutputWorker worker(channel, sink);
  const TerminalSnapshot terminal = waitForTerminal(worker);
  ASSERT_TRUE(terminal.primary_cause.has_value());
  EXPECT_EQ(terminal.primary_cause->source, ConsumptionSource::kResult);
  EXPECT_EQ(terminal.primary_cause->delivery_sequence, 2U);
  EXPECT_EQ(terminal.primary_cause->result_sink, ResultSink::kPreStateWrite);
  EXPECT_EQ(terminal.completed_sink_mask, 15U);
  EXPECT_EQ(terminal.failed_sink_mask, 64U);
  EXPECT_EQ(terminal.skipped_after_termination_mask, 1920U);
  EXPECT_TRUE(terminal.partial_output);
  EXPECT_TRUE(terminal.incomplete_sink_side_effect_possible);
  EXPECT_EQ(terminal.fully_consumed_count, 1U);
  EXPECT_EQ(terminal.released.counts.results, 1U);
  EXPECT_EQ(channel->resultSnapshot().size, 0U);
  EXPECT_EQ(sink->runtimeSnapshot().process_retained_result_count, 1U);
  EXPECT_EQ(sink->runtimeSnapshot().pre_state_row_count, 0U);
  EXPECT_FALSE(terminal.success);
}

TEST(RuntimeOutputWorkerFaultTest,
     ResultPcdOpenFailureKeepsCompletedMaskAndStopsBeforeStateWrite) {
  TemporaryOutputRoot root;
  auto files = std::make_shared<MemoryFileFactory>();
  auto runtime = makeRuntimeOutput(
      root.path(), files, false, false, true, 1);
  auto sink = std::make_shared<RuntimeOutputWorkerSink>(
      std::move(runtime), ResultMessageSelection{true, true, true});
  auto channel = std::make_shared<OutputChannel>();
  ASSERT_TRUE(channel->enqueueEvent(core::SessionStarted{1U}));
  ASSERT_TRUE(channel->enqueueResult(takePublicLease()));
  files->failNextOpen();

  OutputWorker worker(channel, sink);
  const TerminalSnapshot terminal = waitForTerminal(worker);
  ASSERT_TRUE(terminal.primary_cause.has_value());
  EXPECT_EQ(
      terminal.primary_cause->result_sink,
      ResultSink::kPcdAppendOrSegmentWriteCommit);
  EXPECT_EQ(terminal.completed_sink_mask, 15U);
  EXPECT_EQ(terminal.failed_sink_mask, 32U);
  EXPECT_EQ(terminal.skipped_after_termination_mask, 1984U);
  EXPECT_TRUE(terminal.partial_output);
  EXPECT_TRUE(terminal.incomplete_sink_side_effect_possible);
  EXPECT_EQ(sink->runtimeSnapshot().pcd_segment_frame_count, 1U);
  EXPECT_EQ(sink->runtimeSnapshot().pre_state_row_count, 0U);
}

TEST(RuntimeOutputWorkerFaultTest,
     SessionInterruptedPcdFlushFailureUsesEventSequenceAndWatermark) {
  TemporaryOutputRoot root;
  auto files = std::make_shared<MemoryFileFactory>();
  auto runtime = makeRuntimeOutput(
      root.path(), files, false, false, true, 50);
  auto sink = std::make_shared<RuntimeOutputWorkerSink>(
      std::move(runtime), ResultMessageSelection{true, true, true});
  auto channel = std::make_shared<OutputChannel>();
  ASSERT_TRUE(channel->enqueueEvent(core::SessionStarted{1U}));
  ASSERT_TRUE(channel->enqueueResult(takePublicLease()));
  ASSERT_TRUE(channel->enqueueEvent(core::SessionInterrupted{
      1U, 2U, core::SessionInterruptionReason::kExternalInputLoss}));
  files->failNextOpen();

  OutputWorker worker(channel, sink);
  const TerminalSnapshot terminal = waitForTerminal(worker);
  ASSERT_TRUE(terminal.primary_cause.has_value());
  EXPECT_EQ(
      terminal.primary_cause->source,
      ConsumptionSource::kControlEvent);
  EXPECT_EQ(terminal.primary_cause->delivery_sequence, 3U);
  EXPECT_EQ(
      terminal.primary_cause->event_sink,
      ControlEventSink::kPcdSegmentFlush);
  EXPECT_EQ(terminal.last_completed_delivery_sequence, 2U);
  EXPECT_EQ(terminal.completed_sink_mask, 0U);
  EXPECT_EQ(terminal.failed_sink_mask, 1U);
  EXPECT_EQ(terminal.skipped_after_termination_mask, 14U);
  EXPECT_FALSE(terminal.partial_output);
  EXPECT_TRUE(terminal.incomplete_sink_side_effect_possible);
  EXPECT_EQ(terminal.fully_consumed_count, 2U);
}

TEST(RuntimeOutputWorkerFaultTest,
     SessionInterruptedRuntimeFlushFailureDoesNotCloseSession) {
  TemporaryOutputRoot root;
  auto files = std::make_shared<MemoryFileFactory>();
  auto runtime = makeRuntimeOutput(
      root.path(), files, false, false, false, 50);
  auto sink = std::make_shared<RuntimeOutputWorkerSink>(
      std::move(runtime), ResultMessageSelection{true, true, true});
  auto channel = std::make_shared<OutputChannel>();
  ASSERT_TRUE(channel->enqueueEvent(core::SessionStarted{1U}));
  ASSERT_TRUE(channel->enqueueEvent(core::SessionInterrupted{
      1U, 2U, core::SessionInterruptionReason::kExternalInputLoss}));
  files->failNextFlush();

  OutputWorker worker(channel, sink);
  const TerminalSnapshot terminal = waitForTerminal(worker);
  EXPECT_EQ(terminal.completed_sink_mask, 1U);
  EXPECT_EQ(terminal.failed_sink_mask, 2U);
  EXPECT_EQ(terminal.skipped_after_termination_mask, 12U);
  EXPECT_TRUE(terminal.partial_output);
  EXPECT_TRUE(sink->runtimeSnapshot().session_active);
  EXPECT_FALSE(terminal.success);
}

TEST(RuntimeOutputWorkerFaultTest,
     ShutdownPcdFlushFailureIsAnUnsuccessfulLifecycleFault) {
  TemporaryOutputRoot root;
  auto files = std::make_shared<MemoryFileFactory>();
  auto runtime = makeRuntimeOutput(
      root.path(), files, false, false, true, 50);
  auto sink = std::make_shared<RuntimeOutputWorkerSink>(
      std::move(runtime), ResultMessageSelection{true, true, true});
  auto channel = std::make_shared<OutputChannel>();
  ASSERT_TRUE(channel->enqueueEvent(core::SessionStarted{1U}));
  ASSERT_TRUE(channel->enqueueResult(takePublicLease()));
  files->failNextOpen();
  ASSERT_TRUE(channel->closeInputs());

  OutputWorker worker(channel, sink);
  const TerminalSnapshot terminal = waitForTerminal(worker);
  ASSERT_TRUE(terminal.primary_cause.has_value());
  EXPECT_EQ(terminal.primary_cause->source, ConsumptionSource::kLifecycle);
  EXPECT_EQ(terminal.primary_cause->delivery_watermark, 2U);
  EXPECT_EQ(
      terminal.primary_cause->lifecycle_sink,
      LifecycleSink::kPcdFinalFlush);
  EXPECT_EQ(terminal.completed_sink_mask, 0U);
  EXPECT_EQ(terminal.failed_sink_mask, 1U);
  EXPECT_EQ(terminal.skipped_after_termination_mask, 6U);
  EXPECT_FALSE(terminal.success);
}

TEST(RuntimeOutputWorkerFaultTest,
     ShutdownRuntimeFlushFailureCannotBeReportedAsSuccess) {
  TemporaryOutputRoot root;
  auto files = std::make_shared<MemoryFileFactory>();
  auto runtime = makeRuntimeOutput(
      root.path(), files, false, false, false, 50);
  auto sink = std::make_shared<RuntimeOutputWorkerSink>(
      std::move(runtime), ResultMessageSelection{true, true, true});
  auto channel = std::make_shared<OutputChannel>();
  ASSERT_TRUE(channel->enqueueEvent(core::SessionStarted{1U}));
  files->failNextFlush();
  ASSERT_TRUE(channel->closeInputs());

  OutputWorker worker(channel, sink);
  const TerminalSnapshot terminal = waitForTerminal(worker);
  ASSERT_TRUE(terminal.primary_cause.has_value());
  EXPECT_EQ(
      terminal.primary_cause->lifecycle_sink,
      LifecycleSink::kRuntimeFilesFinalFlush);
  EXPECT_EQ(terminal.completed_sink_mask, 1U);
  EXPECT_EQ(terminal.failed_sink_mask, 2U);
  EXPECT_EQ(terminal.skipped_after_termination_mask, 4U);
  EXPECT_TRUE(terminal.partial_output);
  EXPECT_FALSE(terminal.success);
}

}  // namespace
}  // namespace test
}  // namespace ros2
}  // namespace fast_lio
