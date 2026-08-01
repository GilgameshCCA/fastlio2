#include "output_worker_test_support.hpp"
#include "output_channel_test_access.hpp"

#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <thread>
#include <variant>

namespace {

using fast_lio::core::FastLioCore;
using fast_lio::core::InputStatus;
using fast_lio::core::SessionInterrupted;
using fast_lio::core::SessionInterruptionReason;
using fast_lio::core::SessionStarted;
using fast_lio::core::StartStatus;
using fast_lio::core::TerminalFault;
using fast_lio::core::TerminalFaultReason;
using fast_lio::ros2::AdapterFaultReason;
using fast_lio::ros2::AdapterFaultSource;
using fast_lio::ros2::CancellationReason;
using fast_lio::ros2::ImuConversionStatus;
using fast_lio::ros2::OutputChannel;
using fast_lio::ros2::OutputWorker;
using fast_lio::ros2::QueuedControlEvent;
using fast_lio::ros2::ShutdownLatch;
using fast_lio::ros2::TerminationKind;
using fast_lio::ros2::registerOutputChannelCallbacks;
using fast_lio::ros2::test::OutputChannelTestAccess;
using fast_lio::ros2::test::RecordKind;
using fast_lio::ros2::test::ScriptedSink;
using fast_lio::ros2::test::kOutputWorkerTestTimeout;
using fast_lio::ros2::test::makeOutputWorkerCoreConfig;
using fast_lio::ros2::test::takePublicLease;

constexpr auto kTimeoutMilliseconds =
    std::chrono::duration_cast<std::chrono::milliseconds>(
        kOutputWorkerTestTimeout);

// Verifies ordered backlog, selected diagnostics, and later generations.
TEST(OutputWorkerTest, DefersDiagnosticsUntilOrderedIdleWithoutLostGeneration) {
  auto channel = std::make_shared<OutputChannel>();
  auto sink = std::make_shared<ScriptedSink>();
  sink->blockFirstDiagnostic();
  ASSERT_TRUE(channel->enqueueEvent(SessionStarted{1U}));
  ASSERT_TRUE(channel->enqueueEvent(SessionStarted{2U}));
  OutputWorker worker(channel, sink);
  ASSERT_TRUE(worker.start());
  ASSERT_TRUE(sink->waitForDiagnosticCalls(1U));

  ASSERT_TRUE(channel->updateImuDiagnostics(
      ImuConversionStatus::kAccepted, InputStatus::kAccepted));
  ASSERT_TRUE(channel->enqueueEvent(SessionStarted{3U}));
  sink->releaseDiagnostic();
  worker.closeAndJoin();

  const auto terminal = worker.terminalSnapshot();
  EXPECT_TRUE(terminal.finished);
  EXPECT_TRUE(terminal.success);
  ASSERT_GE(sink->recordCount(), 10U);
  EXPECT_EQ(sink->record(0U).kind, RecordKind::kEvent);
  EXPECT_EQ(sink->record(0U).value, 1U);
  EXPECT_EQ(sink->record(2U).value, 2U);
  EXPECT_EQ(sink->record(4U).kind, RecordKind::kDiagnostics);
  EXPECT_EQ(sink->record(4U).value, 1U);
  EXPECT_EQ(sink->record(5U).kind, RecordKind::kEvent);
  EXPECT_EQ(sink->record(5U).value, 3U);
  EXPECT_EQ(sink->record(7U).kind, RecordKind::kDiagnostics);
  EXPECT_EQ(sink->record(7U).value, 2U);
}

// Verifies overflow drains eight smaller events before the ordered fault.
TEST(OutputWorkerTest, EventOverflowDrainsEarlierFifoBeforeAdapterFault) {
  auto channel = std::make_shared<OutputChannel>();
  for (std::uint64_t session_id = 1U; session_id <= 8U; ++session_id) {
    ASSERT_TRUE(channel->enqueueEvent(SessionStarted{session_id}));
  }
  ASSERT_FALSE(channel->enqueueEvent(SessionStarted{9U}));
  auto sink = std::make_shared<ScriptedSink>();
  OutputWorker worker(channel, sink);
  ASSERT_TRUE(worker.start());
  ASSERT_TRUE(worker.waitUntilFinished(kTimeoutMilliseconds));
  worker.join();

  const auto terminal = worker.terminalSnapshot();
  ASSERT_TRUE(terminal.primary_cause.has_value());
  EXPECT_EQ(terminal.primary_cause->kind, TerminationKind::kAdapterFault);
  EXPECT_EQ(terminal.primary_cause->delivery_sequence, 9U);
  EXPECT_EQ(terminal.primary_cause->adapter_fault_reason,
            AdapterFaultReason::kEventFifoOverflow);
  EXPECT_EQ(terminal.fully_consumed_count, 8U);
  ASSERT_EQ(sink->recordCount(), 17U);
  EXPECT_EQ(sink->record(0U).kind, RecordKind::kEvent);
  EXPECT_EQ(sink->record(0U).value, 1U);
  EXPECT_EQ(sink->record(14U).value, 8U);
  EXPECT_EQ(sink->record(16U).kind, RecordKind::kAdapterFault);
}

// Verifies one event, public result, and producer fault merge by sequence.
TEST(OutputWorkerTest, MergesAllThreeOrderedHeadsWithoutTypePriority) {
  auto channel = std::make_shared<OutputChannel>();
  ASSERT_TRUE(channel->enqueueEvent(SessionStarted{1U}));
  ASSERT_TRUE(channel->enqueueResult(takePublicLease()));
  ASSERT_TRUE(channel->reportAdapterFault(
      AdapterFaultReason::kAdapterFault,
      AdapterFaultSource::kResultCallback));
  auto sink = std::make_shared<ScriptedSink>();
  OutputWorker worker(channel, sink);
  ASSERT_TRUE(worker.start());
  ASSERT_TRUE(worker.waitUntilFinished(kTimeoutMilliseconds));
  worker.join();

  const auto terminal = worker.terminalSnapshot();
  ASSERT_EQ(sink->recordCount(), 15U);
  EXPECT_EQ(sink->record(0U).kind, RecordKind::kEvent);
  EXPECT_EQ(sink->record(0U).value, 1U);
  EXPECT_EQ(sink->record(2U).kind, RecordKind::kResult);
  EXPECT_EQ(sink->record(2U).value, 2U);
  EXPECT_EQ(sink->record(14U).kind, RecordKind::kAdapterFault);
  EXPECT_EQ(sink->record(14U).value, 3U);
  EXPECT_EQ(terminal.fully_consumed_count, 2U);
  ASSERT_TRUE(terminal.primary_cause.has_value());
  EXPECT_EQ(terminal.primary_cause->delivery_sequence, 3U);
}

// Verifies old result/session replacement/new result/terminal total ordering.
TEST(OutputWorkerTest, PreservesColdSessionAndTerminalBoundaryOrder) {
  auto channel = std::make_shared<OutputChannel>();
  ASSERT_TRUE(channel->enqueueResult(takePublicLease()));
  ASSERT_TRUE(channel->enqueueEvent(SessionInterrupted{
      1U, 2U, SessionInterruptionReason::kExternalInputLoss}));
  ASSERT_TRUE(channel->enqueueEvent(SessionStarted{2U}));
  ASSERT_TRUE(channel->enqueueResult(takePublicLease()));
  ASSERT_TRUE(channel->enqueueEvent(
      TerminalFault{2U, TerminalFaultReason::kMapCommit}));
  auto sink = std::make_shared<ScriptedSink>();
  OutputWorker worker(channel, sink);
  ASSERT_TRUE(worker.start());
  ASSERT_TRUE(worker.waitUntilFinished(kTimeoutMilliseconds));
  worker.join();

  const auto terminal = worker.terminalSnapshot();
  ASSERT_EQ(sink->recordCount(), 31U);
  EXPECT_EQ(sink->record(0U).value, 1U);
  EXPECT_EQ(sink->record(12U).value, 2U);
  EXPECT_EQ(sink->record(16U).value, 3U);
  EXPECT_EQ(sink->record(18U).value, 4U);
  EXPECT_EQ(sink->record(30U).value, 5U);
  EXPECT_EQ(terminal.fully_consumed_count, 4U);
  ASSERT_TRUE(terminal.primary_cause.has_value());
  EXPECT_EQ(terminal.primary_cause->kind,
            TerminationKind::kCoreTerminalFault);
  EXPECT_EQ(terminal.primary_cause->delivery_sequence, 5U);
  EXPECT_EQ(sink->record(30U).kind, RecordKind::kEvent);
}

// Verifies a real terminal event is published before one completion callback.
TEST(OutputWorkerTest, PublishesCoreFaultBeforeCompletionCallback) {
  auto channel = std::make_shared<OutputChannel>();
  ASSERT_TRUE(channel->enqueueEvent(
      TerminalFault{3U, TerminalFaultReason::kMapCommit}));
  auto sink = std::make_shared<ScriptedSink>();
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
  EXPECT_EQ(
      observed.primary_cause->kind,
      TerminationKind::kCoreTerminalFault);
}

// Verifies between-source node cancellation is successful and bounded.
TEST(OutputWorkerTest, NodeCancellationReleasesPendingWithoutConsumerFault) {
  auto channel = std::make_shared<OutputChannel>();
  auto sink = std::make_shared<ScriptedSink>();
  sink->blockFirstDiagnostic();
  OutputWorker worker(channel, sink);
  ASSERT_TRUE(worker.start());
  ASSERT_TRUE(sink->waitForDiagnosticCalls(1U));
  ASSERT_TRUE(channel->enqueueEvent(SessionStarted{1U}));
  ASSERT_TRUE(worker.requestCancellation(CancellationReason::kNodeRequested));
  sink->releaseDiagnostic();
  ASSERT_TRUE(worker.waitUntilFinished(kTimeoutMilliseconds));
  worker.join();

  const auto terminal = worker.terminalSnapshot();
  ASSERT_TRUE(terminal.primary_cause.has_value());
  EXPECT_EQ(terminal.primary_cause->kind, TerminationKind::kNodeRequested);
  EXPECT_FALSE(terminal.consumer_faulted);
  EXPECT_TRUE(terminal.success);
  EXPECT_EQ(terminal.released.counts.control_events, 1U);
  EXPECT_LE(
      terminal.shutdown_application_work_units,
      OutputWorker::kMaximumShutdownWorkUnits);
  EXPECT_EQ(
      OutputWorker::kMaximumShutdownWorkUnits,
      1U + OutputChannel::kResultCapacity + OutputChannel::kEventCapacity +
          1U + 1U);
}

// Verifies monotonic node latch and context cancellation classifications.
TEST(OutputWorkerTest, ShutdownLatchClassifiesContextWithAcquireRead) {
  ShutdownLatch node_latch;
  EXPECT_FALSE(node_latch.classify(true).has_value());
  EXPECT_EQ(
      node_latch.classify(false),
      CancellationReason::kExternalContext);
  node_latch.requestNodeShutdown();
  EXPECT_TRUE(node_latch.nodeShutdownRequested());
  EXPECT_EQ(
      node_latch.classify(true),
      CancellationReason::kNodeRequested);
  EXPECT_EQ(
      node_latch.classify(false),
      CancellationReason::kNodeRequested);

  ShutdownLatch synchronized_latch;
  std::mutex gate_mutex;
  std::condition_variable gate_condition;
  bool reader_ready = false;
  bool saw_latch = false;
  int shutdown_payload = 0;
  int observed_payload = 0;
  std::thread reader([&] {
    {
      std::lock_guard<std::mutex> lock(gate_mutex);
      reader_ready = true;
      gate_condition.notify_all();
    }
    const auto deadline =
        std::chrono::steady_clock::now() + kOutputWorkerTestTimeout;
    while (!synchronized_latch.nodeShutdownRequested() &&
           std::chrono::steady_clock::now() < deadline) {
      std::this_thread::yield();
    }
    saw_latch = synchronized_latch.nodeShutdownRequested();
    if (saw_latch) {
      observed_payload = shutdown_payload;
    }
  });
  {
    std::unique_lock<std::mutex> lock(gate_mutex);
    ASSERT_TRUE(gate_condition.wait_for(
        lock,
        kOutputWorkerTestTimeout,
        [&reader_ready] { return reader_ready; }));
  }
  shutdown_payload = 42;
  synchronized_latch.requestNodeShutdown();
  reader.join();
  EXPECT_TRUE(saw_latch);
  EXPECT_EQ(observed_payload, 42);
}

// Verifies concurrent close/join and destructor paths leave no live thread.
TEST(OutputWorkerTest, RepeatedConcurrentCloseAndDestructorJoinSafely) {
  auto channel = std::make_shared<OutputChannel>();
  auto sink = std::make_shared<ScriptedSink>();
  {
    OutputWorker worker(channel, sink);
    ASSERT_TRUE(worker.start());
    std::array<std::thread, 4> closers;
    for (auto& closer : closers) {
      closer = std::thread([&worker] {
        worker.closeAndJoin();
        worker.closeAndJoin();
      });
    }
    for (auto& closer : closers) {
      closer.join();
    }
    EXPECT_TRUE(worker.terminalSnapshot().finished);
  }
  EXPECT_GE(sink->recordCount(), 4U);

  auto destructor_channel = std::make_shared<OutputChannel>();
  auto destructor_sink = std::make_shared<ScriptedSink>();
  {
    OutputWorker worker(destructor_channel, destructor_sink);
    ASSERT_TRUE(worker.start());
  }
  EXPECT_GE(destructor_sink->recordCount(), 4U);
}

// Verifies core callbacks retain only channel lifetime and enqueue public data.
TEST(OutputWorkerTest, CoreCallbacksCaptureSharedChannelWithoutNodePointer) {
  auto core =
      std::make_unique<FastLioCore>(makeOutputWorkerCoreConfig());
  auto channel = std::make_shared<OutputChannel>();
  std::weak_ptr<OutputChannel> weak_channel = channel;
  ASSERT_TRUE(registerOutputChannelCallbacks(*core, channel));
  channel.reset();
  ASSERT_FALSE(weak_channel.expired());
  ASSERT_EQ(core->start().status, StartStatus::kSuccess);

  auto retained = weak_channel.lock();
  ASSERT_TRUE(retained);
  const auto deadline =
      std::chrono::steady_clock::now() + kOutputWorkerTestTimeout;
  while (retained->eventSnapshot().accepted_count == 0U &&
         std::chrono::steady_clock::now() < deadline) {
    std::this_thread::yield();
  }
  ASSERT_EQ(retained->eventSnapshot().accepted_count, 1U);
  auto started = OutputChannelTestAccess::tryPopNextOrdered(*retained);
  ASSERT_TRUE(started.has_value());
  ASSERT_TRUE(std::holds_alternative<QueuedControlEvent>(*started));
  core->stop();
  core.reset();
  retained.reset();
  EXPECT_TRUE(weak_channel.expired());
}

}  // namespace
