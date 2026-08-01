#include "output_channel.hpp"
#include "output_channel_test_access.hpp"

#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <thread>
#include <variant>
#include <vector>

namespace {

constexpr auto kTestTimeout = std::chrono::seconds(10);

using fast_lio::core::ControlEvent;
using fast_lio::core::ImuInitializationCompleted;
using fast_lio::core::SessionInterrupted;
using fast_lio::core::SessionInterruptionReason;
using fast_lio::core::SessionStarted;
using fast_lio::core::TerminalFault;
using fast_lio::core::TerminalFaultReason;
using fast_lio::ros2::AdapterFaultReason;
using fast_lio::ros2::AdapterFaultSource;
using fast_lio::ros2::OutputChannel;
using fast_lio::ros2::QueuedAdapterFault;
using fast_lio::ros2::QueuedControlEvent;
using fast_lio::ros2::test::OutputChannelTestAccess;

/** One reusable condition-variable gate for deterministic thread release. */
class StartGate {
 public:
  // Waits with a fixed timeout until release() opens the gate.
  bool wait() {
    std::unique_lock<std::mutex> lock(mutex_);
    return condition_.wait_for(
        lock, kTestTimeout, [this] { return open_; });
  }

  // Opens the gate once and wakes every waiter.
  void release() {
    std::lock_guard<std::mutex> lock(mutex_);
    open_ = true;
    condition_.notify_all();
  }

 private:
  std::mutex mutex_;
  std::condition_variable condition_;
  bool open_ = false;
};

// Returns one distinct SessionStarted event for bounded queue tests.
ControlEvent makeStarted(std::uint64_t session_id) {
  return SessionStarted{session_id};
}

// Verifies all four closed event alternatives retain FIFO order and values.
TEST(EventQueueTest, RetainsAllFourEventAlternativesInFifoOrder) {
  OutputChannel channel;
  const std::array<ControlEvent, 4> events = {
      SessionStarted{7U},
      SessionInterrupted{
          7U, 8U, SessionInterruptionReason::kExternalInputLoss},
      ImuInitializationCompleted{8U, 12.5},
      TerminalFault{8U, TerminalFaultReason::kMapCommit}};

  for (const auto& event : events) {
    EXPECT_TRUE(channel.enqueueEvent(event));
  }

  const auto snapshot = channel.eventSnapshot();
  EXPECT_EQ(snapshot.capacity, 8U);
  EXPECT_EQ(snapshot.size, 4U);
  EXPECT_EQ(snapshot.high_watermark, 4U);
  EXPECT_EQ(snapshot.accepted_count, 4U);
  EXPECT_EQ(snapshot.rejected_count, 0U);
  EXPECT_FALSE(snapshot.input_closed);

  for (std::size_t index = 0; index < events.size(); ++index) {
    auto item = OutputChannelTestAccess::tryPopNextOrdered(channel);
    ASSERT_TRUE(item.has_value());
    ASSERT_TRUE(std::holds_alternative<QueuedControlEvent>(*item));
    const auto& queued = std::get<QueuedControlEvent>(*item);
    EXPECT_EQ(queued.delivery_sequence, index + 1U);
    EXPECT_EQ(queued.event.index(), index);
    if (index == 0U) {
      EXPECT_EQ(std::get<SessionStarted>(queued.event).session_id, 7U);
    } else if (index == 1U) {
      const auto& interrupted =
          std::get<SessionInterrupted>(queued.event);
      EXPECT_EQ(interrupted.old_session_id, 7U);
      EXPECT_EQ(interrupted.new_session_id, 8U);
      EXPECT_EQ(
          interrupted.reason,
          SessionInterruptionReason::kExternalInputLoss);
    } else if (index == 2U) {
      const auto& initialized =
          std::get<ImuInitializationCompleted>(queued.event);
      EXPECT_EQ(initialized.session_id, 8U);
      EXPECT_DOUBLE_EQ(initialized.lidar_end_time_seconds, 12.5);
    } else {
      const auto& terminal = std::get<TerminalFault>(queued.event);
      EXPECT_EQ(terminal.session_id, 8U);
      EXPECT_EQ(terminal.reason, TerminalFaultReason::kMapCommit);
    }
  }
  EXPECT_FALSE(OutputChannelTestAccess::tryPopNextOrdered(channel).has_value());
}

// Verifies a stalled full FIFO preserves eight events and latches one fault.
TEST(EventQueueTest, NinthEventLatchesFirstFaultAndClosesAllInputs) {
  OutputChannel channel;
  for (std::uint64_t session_id = 1; session_id <= 8U; ++session_id) {
    ASSERT_TRUE(channel.enqueueEvent(makeStarted(session_id)));
  }
  EXPECT_FALSE(channel.enqueueEvent(makeStarted(9U)));
  EXPECT_FALSE(channel.enqueueEvent(makeStarted(10U)));

  const auto events = channel.eventSnapshot();
  EXPECT_EQ(events.size, 8U);
  EXPECT_EQ(events.high_watermark, 8U);
  EXPECT_EQ(events.accepted_count, 8U);
  EXPECT_EQ(events.rejected_count, 2U);
  EXPECT_EQ(events.overflow_count, 1U);
  EXPECT_TRUE(events.input_closed);
  EXPECT_TRUE(channel.resultSnapshot().input_closed);

  const auto fault = channel.adapterFaultSnapshot();
  ASSERT_TRUE(fault.first_fault.has_value());
  EXPECT_EQ(fault.first_fault->delivery_sequence, 9U);
  EXPECT_EQ(fault.first_fault->reason,
            AdapterFaultReason::kEventFifoOverflow);
  EXPECT_EQ(fault.first_fault->source,
            AdapterFaultSource::kControlEventCallback);
  EXPECT_TRUE(fault.pending);
  EXPECT_TRUE(fault.all_inputs_closed);
  EXPECT_EQ(fault.secondary_count, 0U);

  for (std::uint64_t sequence = 1; sequence <= 8U; ++sequence) {
    auto item = OutputChannelTestAccess::tryPopNextOrdered(channel);
    ASSERT_TRUE(item.has_value());
    ASSERT_TRUE(std::holds_alternative<QueuedControlEvent>(*item));
    EXPECT_EQ(
        std::get<QueuedControlEvent>(*item).delivery_sequence, sequence);
  }
  auto terminal = OutputChannelTestAccess::tryPopNextOrdered(channel);
  ASSERT_TRUE(terminal.has_value());
  ASSERT_TRUE(std::holds_alternative<QueuedAdapterFault>(*terminal));
  EXPECT_EQ(
      std::get<QueuedAdapterFault>(*terminal).delivery_sequence, 9U);
  EXPECT_FALSE(OutputChannelTestAccess::tryPopNextOrdered(channel).has_value());
}

// Verifies a core TerminalFault and producer fault obey one global order.
TEST(EventQueueTest, OrdersTerminalAndAdapterFaultByDetectionSequence) {
  OutputChannel terminal_first;
  ASSERT_TRUE(terminal_first.enqueueEvent(
      TerminalFault{3U, TerminalFaultReason::kInternalInvariant}));
  ASSERT_TRUE(terminal_first.reportAdapterFault(
      AdapterFaultReason::kAdapterFault,
      AdapterFaultSource::kResultCallback));

  auto first = OutputChannelTestAccess::tryPopNextOrdered(terminal_first);
  auto second = OutputChannelTestAccess::tryPopNextOrdered(terminal_first);
  ASSERT_TRUE(first.has_value());
  ASSERT_TRUE(second.has_value());
  ASSERT_TRUE(std::holds_alternative<QueuedControlEvent>(*first));
  ASSERT_TRUE(std::holds_alternative<QueuedAdapterFault>(*second));
  EXPECT_EQ(std::get<QueuedControlEvent>(*first).delivery_sequence, 1U);
  EXPECT_EQ(std::get<QueuedAdapterFault>(*second).delivery_sequence, 2U);

  OutputChannel adapter_first;
  ASSERT_TRUE(adapter_first.reportAdapterFault(
      AdapterFaultReason::kAdapterFault,
      AdapterFaultSource::kResultCallback));
  EXPECT_FALSE(adapter_first.enqueueEvent(
      TerminalFault{4U, TerminalFaultReason::kInternalInvariant}));
  EXPECT_FALSE(adapter_first.reportAdapterFault(
      AdapterFaultReason::kEventFifoOverflow,
      AdapterFaultSource::kControlEventCallback));

  const auto fault = adapter_first.adapterFaultSnapshot();
  ASSERT_TRUE(fault.first_fault.has_value());
  EXPECT_EQ(fault.first_fault->reason, AdapterFaultReason::kAdapterFault);
  EXPECT_EQ(fault.first_fault->source, AdapterFaultSource::kResultCallback);
  EXPECT_EQ(fault.secondary_count, 1U);
  EXPECT_EQ(fault.rejected_count, 1U);
  EXPECT_EQ(adapter_first.eventSnapshot().rejected_count, 1U);
}

// Verifies concurrent callback overflow stays fixed and first-fault-wins.
TEST(EventQueueTest, ConcurrentProducersOverflowOnlyOneFixedFifo) {
  OutputChannel channel;
  StartGate gate;
  std::array<bool, 16> gate_opened{};
  std::vector<std::thread> producers;
  producers.reserve(16U);
  for (std::uint64_t session_id = 1; session_id <= 16U; ++session_id) {
    producers.emplace_back([&channel, &gate, &gate_opened, session_id] {
      gate_opened[session_id - 1U] = gate.wait();
      if (!gate_opened[session_id - 1U]) {
        return;
      }
      channel.enqueueEvent(makeStarted(session_id));
    });
  }
  gate.release();
  for (auto& producer : producers) {
    producer.join();
  }
  for (bool opened : gate_opened) {
    ASSERT_TRUE(opened);
  }

  const auto events = channel.eventSnapshot();
  EXPECT_EQ(events.accepted_count, 8U);
  EXPECT_EQ(events.rejected_count, 8U);
  EXPECT_EQ(events.size, 8U);
  EXPECT_EQ(events.overflow_count, 1U);
  const auto fault = channel.adapterFaultSnapshot();
  ASSERT_TRUE(fault.first_fault.has_value());
  EXPECT_EQ(fault.first_fault->delivery_sequence, 9U);
  EXPECT_EQ(fault.secondary_count, 0U);
}

// Verifies shutdown and one callback race has one legal lock-linearized result.
TEST(EventQueueTest, ShutdownRaceEitherAcceptsBeforeCloseOrRejectsAfterClose) {
  OutputChannel channel;
  StartGate gate;
  bool accepted = false;
  bool producer_released = false;
  bool shutdown_released = false;
  std::thread producer([&] {
    producer_released = gate.wait();
    if (!producer_released) {
      return;
    }
    accepted = channel.enqueueEvent(makeStarted(1U));
  });
  std::thread shutdown([&] {
    shutdown_released = gate.wait();
    if (!shutdown_released) {
      return;
    }
    channel.closeInputs();
  });
  gate.release();
  producer.join();
  shutdown.join();
  ASSERT_TRUE(producer_released);
  ASSERT_TRUE(shutdown_released);

  const auto events = channel.eventSnapshot();
  EXPECT_TRUE(events.input_closed);
  EXPECT_TRUE(channel.resultSnapshot().input_closed);
  EXPECT_EQ(events.accepted_count, accepted ? 1U : 0U);
  EXPECT_EQ(events.rejected_count, accepted ? 0U : 1U);
  EXPECT_LE(events.size, 1U);
  EXPECT_FALSE(channel.closeInputs());
}

}  // namespace
