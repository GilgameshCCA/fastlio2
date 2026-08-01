#include "output_channel.hpp"
#include "output_channel_test_access.hpp"

#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <thread>
#include <variant>

#include "fast_lio/core/fast_lio_core.hpp"

namespace {

using fast_lio::core::CoreLifecycle;
using fast_lio::core::ControlEvent;
using fast_lio::core::FastLioCore;
using fast_lio::core::FastLioCoreConfig;
using fast_lio::core::FrameResultLease;
using fast_lio::core::ImuSample;
using fast_lio::core::InputStatus;
using fast_lio::core::Mid360Frame;
using fast_lio::core::Mid360Point;
using fast_lio::core::StartStatus;
using fast_lio::ros2::CancellationReason;
using fast_lio::ros2::OutputChannel;
using fast_lio::ros2::OrderedChannelItem;
using fast_lio::ros2::QueuedControlEvent;
using fast_lio::ros2::QueuedFrameResult;
using fast_lio::ros2::test::OutputChannelTestAccess;

constexpr auto kTestTimeout = std::chrono::seconds(10);

// Returns one public core configuration with the frozen Q=4 capacity.
FastLioCoreConfig makeCoreConfig() {
  FastLioCoreConfig config;
  config.frontend.preprocessing = {false, 4, 0.01, 1};
  config.mapping.scan_voxel_leaf_size = 0.25;
  config.outputs.downsampled_world = true;
  config.result_queue_capacity = OutputChannel::kResultCapacity;
  return config;
}

// Returns one fixed plane frame that reaches public mapping output.
Mid360Frame makeFrame(double timestamp_seconds) {
  Mid360Frame frame;
  frame.timestamp_seconds = timestamp_seconds;
  frame.points.push_back({});
  for (int x = -1; x <= 1; ++x) {
    for (int y = -1; y <= 1; ++y) {
      frame.points.push_back(Mid360Point{
          static_cast<float>(x),
          static_cast<float>(y),
          1.0F,
          static_cast<std::uint8_t>((x + 1) * 3 + y + 2),
          0x10,
          0,
          0});
    }
  }
  return frame;
}

// Returns one finite native-unit public IMU sample.
ImuSample makeImu(double timestamp_seconds) {
  return {
      timestamp_seconds,
      {0.0, 0.0, 1.0},
      {0.0, 0.0, 0.0}};
}

// Registers the queue callback and starts one public installed core.
void startCore(
    FastLioCore& core,
    OutputChannel& channel,
    bool forward_events = false) {
  if (!core.setResultCallback(
          [&channel](FrameResultLease&& lease) {
            channel.enqueueResult(std::move(lease));
          }) ||
      !core.setEventCallback(
          [&channel, forward_events](const ControlEvent& event) {
            if (forward_events) {
              channel.enqueueEvent(event);
            }
          }) ||
      core.start().status != StartStatus::kSuccess) {
    throw std::runtime_error("public result-queue test core did not start");
  }
}

// Pushes public input until the queue has accepted the requested result count.
void driveUntilAccepted(
    FastLioCore& core,
    OutputChannel& channel,
    std::uint64_t target,
    std::size_t& input_index) {
  const auto deadline = std::chrono::steady_clock::now() + kTestTimeout;
  while (channel.resultSnapshot().accepted_count < target) {
    if (std::chrono::steady_clock::now() >= deadline || input_index >= 512U) {
      throw std::runtime_error("public result callback did not reach target");
    }
    const std::uint64_t count_before =
        channel.resultSnapshot().accepted_count;
    const std::size_t group_count = input_index == 0 ? 16U : 1U;
    for (std::size_t group = 0; group < group_count; ++group) {
      const double timestamp = static_cast<double>(input_index) * 0.01;
      ++input_index;
      if (core.pushLidar(makeFrame(timestamp)).status !=
              InputStatus::kAccepted ||
          core.pushImu(makeImu(timestamp)).status != InputStatus::kAccepted) {
        throw std::runtime_error("public result-queue test input was rejected");
      }
    }
    while (channel.resultSnapshot().accepted_count == count_before) {
      if (std::chrono::steady_clock::now() >= deadline) {
        throw std::runtime_error("public result callback did not advance");
      }
      std::this_thread::yield();
    }
  }
}

// Pushes public input until the core has offered the requested callback count.
void driveUntilDelivered(
    FastLioCore& core,
    std::uint64_t target,
    std::size_t& input_index) {
  const auto deadline = std::chrono::steady_clock::now() + kTestTimeout;
  while (core.state().outputs.delivered_frame_results < target) {
    if (std::chrono::steady_clock::now() >= deadline || input_index >= 512U) {
      throw std::runtime_error("public core delivery did not reach target");
    }
    const std::uint64_t count_before =
        core.state().outputs.delivered_frame_results;
    const std::size_t group_count = input_index == 0 ? 16U : 1U;
    for (std::size_t group = 0; group < group_count; ++group) {
      const double timestamp = static_cast<double>(input_index) * 0.01;
      ++input_index;
      if (core.pushLidar(makeFrame(timestamp)).status !=
              InputStatus::kAccepted ||
          core.pushImu(makeImu(timestamp)).status != InputStatus::kAccepted) {
        throw std::runtime_error("public close-path input was rejected");
      }
    }
    while (core.state().outputs.delivered_frame_results == count_before) {
      if (std::chrono::steady_clock::now() >= deadline) {
        throw std::runtime_error("public core delivery did not advance");
      }
      std::this_thread::yield();
    }
  }
}

// Moves every retained result out in queue order.
std::array<std::optional<QueuedFrameResult>, 4> popAll(
    OutputChannel& channel) {
  std::array<std::optional<QueuedFrameResult>, 4> results;
  for (auto& result : results) {
    result = OutputChannelTestAccess::tryPopResult(channel);
  }
  return results;
}

// Verifies the empty fixed-capacity snapshot and empty-pop behavior.
TEST(ResultQueueTest, StartsIdleWithFixedCapacity) {
  OutputChannel channel;
  const auto snapshot = channel.resultSnapshot();

  EXPECT_EQ(snapshot.capacity, 4U);
  EXPECT_EQ(snapshot.size, 0U);
  EXPECT_EQ(snapshot.high_watermark, 0U);
  EXPECT_EQ(snapshot.accepted_count, 0U);
  EXPECT_EQ(snapshot.dropped_oldest_count, 0U);
  EXPECT_EQ(snapshot.rejected_count, 0U);
  EXPECT_EQ(snapshot.capacity_reached_session_count, 0U);
  EXPECT_FALSE(snapshot.input_closed);
  EXPECT_FALSE(OutputChannelTestAccess::tryPopResult(channel).has_value());
  EXPECT_EQ(
      makeCoreConfig().result_queue_capacity +
          fast_lio::core::kResultPoolExtraSlots,
      6U);
}

// Verifies Q overflow drops sequence 1 and retains sequences 2 through 5.
TEST(ResultQueueTest, DropsOldestAndKeepsNewestPublicLeases) {
  OutputChannel channel;
  FastLioCore core(makeCoreConfig());
  startCore(core, channel);
  std::size_t input_index = 0;
  driveUntilAccepted(core, channel, 5U, input_index);
  core.stop();

  const auto snapshot = channel.resultSnapshot();
  ASSERT_GE(snapshot.accepted_count, 5U);
  EXPECT_EQ(snapshot.size, 4U);
  EXPECT_EQ(snapshot.high_watermark, 4U);
  EXPECT_EQ(snapshot.capacity_reached_session_count, 1U);
  EXPECT_EQ(
      snapshot.dropped_oldest_count,
      snapshot.accepted_count - snapshot.size);
  EXPECT_EQ(core.state().outputs.pool_exhausted_frame_results, 0U);
  EXPECT_EQ(core.state().lifecycle, CoreLifecycle::kStopped);

  auto retained = popAll(channel);
  for (std::size_t index = 0; index < retained.size(); ++index) {
    ASSERT_TRUE(retained[index].has_value());
    EXPECT_TRUE(static_cast<bool>(retained[index]->lease));
    EXPECT_EQ(
        retained[index]->delivery_sequence,
        snapshot.accepted_count - 3U + index);
  }
  EXPECT_FALSE(OutputChannelTestAccess::tryPopResult(channel).has_value());

  retained[2].reset();
  retained[0].reset();
  retained[3].reset();
  retained[1].reset();
  EXPECT_EQ(channel.resultSnapshot().size, 0U);
}

// Verifies one slow held consumer cannot backpressure the callback or core.
TEST(ResultQueueTest, SlowConsumerRemainsBoundedWithoutCorePoolExhaustion) {
  OutputChannel channel;
  FastLioCore core(makeCoreConfig());
  startCore(core, channel);
  std::size_t input_index = 0;
  driveUntilAccepted(core, channel, 1U, input_index);
  auto held = OutputChannelTestAccess::tryPopResult(channel);
  ASSERT_TRUE(held.has_value());

  driveUntilAccepted(core, channel, 12U, input_index);
  core.stop();
  const auto snapshot = channel.resultSnapshot();
  EXPECT_EQ(snapshot.size, 4U);
  EXPECT_EQ(snapshot.high_watermark, 4U);
  EXPECT_EQ(
      snapshot.dropped_oldest_count,
      snapshot.accepted_count - snapshot.size - 1U);
  EXPECT_EQ(core.state().outputs.pool_exhausted_frame_results, 0U);

  held.reset();
  auto retained = popAll(channel);
  for (auto& result : retained) {
    result.reset();
  }
}

// Verifies close rejection and one public lease surviving core destruction.
TEST(ResultQueueTest, CloseRejectsCallbacksAndLeaseOutlivesCore) {
  OutputChannel channel;
  std::optional<QueuedFrameResult> held;
  std::uint64_t accepted_before_close = 0;
  {
    auto core = std::make_unique<FastLioCore>(makeCoreConfig());
    startCore(*core, channel);
    std::size_t input_index = 0;
    driveUntilAccepted(*core, channel, 1U, input_index);
    held = OutputChannelTestAccess::tryPopResult(channel);
    ASSERT_TRUE(held.has_value());
    ASSERT_TRUE(static_cast<bool>(held->lease));

    accepted_before_close = channel.resultSnapshot().accepted_count;
    EXPECT_TRUE(channel.closeResultInput());
    EXPECT_FALSE(channel.closeResultInput());
    const std::uint64_t delivered_before =
        core->state().outputs.delivered_frame_results;
    driveUntilDelivered(*core, delivered_before + 3U, input_index);
    core->stop();
    EXPECT_GE(channel.resultSnapshot().rejected_count, 3U);
  }

  const auto snapshot = channel.resultSnapshot();
  EXPECT_TRUE(snapshot.input_closed);
  EXPECT_EQ(snapshot.accepted_count, accepted_before_close);
  ASSERT_TRUE(held.has_value());
  EXPECT_TRUE(static_cast<bool>(held->lease));
  EXPECT_NE(held->lease.get(), nullptr);
  held.reset();
}

// Verifies public core event and result callbacks share one monotonic order.
TEST(ResultQueueTest, SharesSequenceAcrossPublicEventAndResultCallbacks) {
  OutputChannel channel;
  FastLioCore core(makeCoreConfig());
  startCore(core, channel, true);
  std::size_t input_index = 0;
  driveUntilAccepted(core, channel, 1U, input_index);
  core.stop();

  bool saw_event = false;
  bool saw_result = false;
  std::uint64_t previous_sequence = 0;
  while (auto item = OutputChannelTestAccess::tryPopNextOrdered(channel)) {
    const std::uint64_t sequence = std::visit(
        [](const auto& value) { return value.delivery_sequence; }, *item);
    EXPECT_GT(sequence, previous_sequence);
    previous_sequence = sequence;
    saw_event = saw_event ||
        std::holds_alternative<QueuedControlEvent>(*item);
    saw_result = saw_result ||
        std::holds_alternative<QueuedFrameResult>(*item);
  }

  EXPECT_TRUE(saw_event);
  EXPECT_TRUE(saw_result);
  EXPECT_EQ(core.state().outputs.pool_exhausted_frame_results, 0U);
}

// Verifies cancellation keeps retained public leases for bounded release.
TEST(ResultQueueTest, CancellationBlocksDirectResultPop) {
  OutputChannel channel;
  FastLioCore core(makeCoreConfig());
  startCore(core, channel);
  std::size_t input_index = 0;
  driveUntilAccepted(core, channel, 1U, input_index);
  core.stop();

  const std::size_t retained = channel.resultSnapshot().size;
  ASSERT_GT(retained, 0U);
  ASSERT_TRUE(channel.requestCancellation(
      CancellationReason::kExternalContext));
  EXPECT_FALSE(OutputChannelTestAccess::tryPopResult(channel).has_value());
  const auto released = channel.closeAndReleasePending();
  EXPECT_EQ(released.counts.results, retained);
  EXPECT_EQ(channel.resultSnapshot().size, 0U);
}

}  // namespace
