#include "fast_lio_node.hpp"
#include "output_channel_long_run_test_support.hpp"
#include "output_channel_test_access.hpp"
#include "output_worker_test_support.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <utility>
#include <variant>

namespace {

using fast_lio::core::ControlEvent;
using fast_lio::core::FastLioCore;
using fast_lio::core::SessionInterrupted;
using fast_lio::core::SessionInterruptionReason;
using fast_lio::core::SessionStarted;
using fast_lio::core::StartStatus;
using fast_lio::ros2::AdapterFaultReason;
using fast_lio::ros2::DdsLossEvidence;
using fast_lio::ros2::FastLioNode;
using fast_lio::ros2::ImuConversionStatus;
using fast_lio::ros2::Mid360ConversionStatus;
using fast_lio::ros2::OutputChannel;
using fast_lio::ros2::OutputWorker;
using fast_lio::ros2::QueuedControlEvent;
using fast_lio::ros2::ResultSink;
using fast_lio::ros2::test::OutputChannelTestAccess;
using fast_lio::ros2::test::ScriptedSink;
using fast_lio::ros2::test::drivePublicResults;
using fast_lio::ros2::test::kFreshNodeCycles;
using fast_lio::ros2::test::kMeasuredResultCycles;
using fast_lio::ros2::test::kOutputWorkerTestTimeout;
using fast_lio::ros2::test::kSessionEventRounds;
using fast_lio::ros2::test::kTotalResultCycles;
using fast_lio::ros2::test::kWarmupResultCycles;
using fast_lio::ros2::test::makeOutputWorkerCoreConfig;
using fast_lio::ros2::test::makeLongRunContext;
using fast_lio::ros2::test::makeLongRunNodeOptions;
using fast_lio::ros2::test::readPeakResidentBytes;
using fast_lio::ros2::test::readResidentBytes;
using fast_lio::ros2::test::recordMetric;
using fast_lio::ros2::test::takePublicLease;

/**
 * Long-run evidence for only the fixed output-channel ownership boundary.
 *
 * The tests use public core leases and by-value control events, record RSS as
 * process-level context, and assert only channel-owned capacities and accounting.
 * They do not infer a bound for the core map, PCL, DDS/RMW, files, or disk.
 */

// Verifies 10000 real leases cycle through fixed Q=4 slow-consumer storage.
TEST(OutputChannelLongRunTest, TenThousandPublicResultsRemainFixedCapacity) {
  auto channel = std::make_shared<OutputChannel>();
  FastLioCore core(makeOutputWorkerCoreConfig());
  ASSERT_TRUE(core.setResultCallback(
      [channel](auto&& lease) {
        channel->enqueueResult(std::move(lease));
      }));
  ASSERT_TRUE(core.setEventCallback([](const ControlEvent&) {}));
  ASSERT_EQ(core.start().status, StartStatus::kSuccess);

  std::size_t input_index = 0;
  ASSERT_TRUE(drivePublicResults(
      core, *channel, kWarmupResultCycles, input_index));
  const auto warm_rss = readResidentBytes();
  ASSERT_TRUE(warm_rss.has_value());
  ASSERT_TRUE(drivePublicResults(
      core, *channel, kTotalResultCycles, input_index));
  core.stop();

  for (std::uint64_t index = 0; index < kMeasuredResultCycles; ++index) {
    ASSERT_TRUE(channel->updateLidarDiagnostics(
        Mid360ConversionStatus::kPointCountMismatch,
        std::nullopt));
    ASSERT_TRUE(channel->updateImuDiagnostics(
        ImuConversionStatus::kNonFiniteTimestamp,
        std::nullopt));
  }

  const auto result = channel->resultSnapshot();
  const auto diagnostics = channel->diagnosticsSnapshot();
  const auto end_rss = readResidentBytes();
  const auto peak_rss = readPeakResidentBytes();
  ASSERT_TRUE(end_rss.has_value());
  ASSERT_TRUE(peak_rss.has_value());
  EXPECT_EQ(result.capacity, OutputChannel::kResultCapacity);
  EXPECT_EQ(result.size, OutputChannel::kResultCapacity);
  EXPECT_EQ(result.high_watermark, OutputChannel::kResultCapacity);
  EXPECT_EQ(result.accepted_count, kTotalResultCycles);
  EXPECT_EQ(
      result.dropped_oldest_count,
      kTotalResultCycles - OutputChannel::kResultCapacity);
  EXPECT_EQ(result.rejected_count, 0U);
  EXPECT_EQ(
      core.state().outputs.delivered_frame_results,
      kTotalResultCycles);
  EXPECT_EQ(core.state().outputs.pool_exhausted_frame_results, 0U);
  EXPECT_EQ(
      diagnostics.snapshot_generation,
      2U * kMeasuredResultCycles + 1U);
  EXPECT_EQ(diagnostics.overwritten_reason_count,
            2U * kMeasuredResultCycles - 1U);
  EXPECT_EQ(diagnostics.lidar_dds_loss, DdsLossEvidence::kUnknown);
  EXPECT_EQ(diagnostics.imu_dds_loss, DdsLossEvidence::kUnknown);

  const auto released = channel->closeAndReleasePending();
  const std::uint64_t returned_leases =
      result.dropped_oldest_count + released.counts.results;
  EXPECT_EQ(released.counts.results, OutputChannel::kResultCapacity);
  EXPECT_EQ(returned_leases, kTotalResultCycles);

  recordMetric("warmup_result_cycles", kWarmupResultCycles);
  recordMetric("measured_result_cycles", kMeasuredResultCycles);
  recordMetric("result_capacity", result.capacity);
  recordMetric("result_high_watermark", result.high_watermark);
  recordMetric("result_accepted", result.accepted_count);
  recordMetric("result_dropped_oldest", result.dropped_oldest_count);
  recordMetric("result_released", released.counts.results);
  recordMetric("lease_return_accounted", returned_leases);
  recordMetric("diagnostic_generation", diagnostics.snapshot_generation);
  recordMetric(
      "diagnostic_reason_overwrites",
      diagnostics.overwritten_reason_count);
  recordMetric("rss_warm_bytes", *warm_rss);
  recordMetric("rss_end_bytes", *end_rss);
  recordMetric("rss_peak_bytes", *peak_rss);
  recordMetric("output_channel_object_bytes", sizeof(OutputChannel));
  recordMetric(
      "input_diagnostics_snapshot_bytes",
      sizeof(fast_lio::ros2::InputDiagnosticsSnapshot));
  recordMetric(
      "terminal_snapshot_bytes",
      sizeof(fast_lio::ros2::TerminalSnapshot));
}

// Verifies repeated full session batches reuse exactly eight event slots.
TEST(OutputChannelLongRunTest, RepeatedSessionBatchesReuseFixedEventFifo) {
  OutputChannel channel;
  std::uint64_t expected_sequence = 1U;
  for (std::size_t round = 0; round < kSessionEventRounds; ++round) {
    for (std::size_t index = 0; index < OutputChannel::kEventCapacity; ++index) {
      const std::uint64_t session = round * OutputChannel::kEventCapacity + index;
      if (index % 2U == 0U) {
        ASSERT_TRUE(channel.enqueueEvent(SessionStarted{session}));
      } else {
        ASSERT_TRUE(channel.enqueueEvent(SessionInterrupted{
            session - 1U,
            session,
            SessionInterruptionReason::kExternalInputLoss}));
      }
    }
    EXPECT_EQ(channel.eventSnapshot().size, OutputChannel::kEventCapacity);
    for (std::size_t index = 0; index < OutputChannel::kEventCapacity; ++index) {
      auto item = OutputChannelTestAccess::tryPopNextOrdered(channel);
      ASSERT_TRUE(item.has_value());
      ASSERT_TRUE(std::holds_alternative<QueuedControlEvent>(*item));
      EXPECT_EQ(
          std::get<QueuedControlEvent>(*item).delivery_sequence,
          expected_sequence);
      ++expected_sequence;
    }
  }

  const auto snapshot = channel.eventSnapshot();
  EXPECT_EQ(snapshot.capacity, OutputChannel::kEventCapacity);
  EXPECT_EQ(snapshot.size, 0U);
  EXPECT_EQ(snapshot.high_watermark, OutputChannel::kEventCapacity);
  EXPECT_EQ(
      snapshot.accepted_count,
      kSessionEventRounds * OutputChannel::kEventCapacity);
  EXPECT_EQ(snapshot.rejected_count, 0U);
  EXPECT_EQ(snapshot.overflow_count, 0U);
  recordMetric("event_capacity", snapshot.capacity);
  recordMetric("event_high_watermark", snapshot.high_watermark);
  recordMetric("event_accepted", snapshot.accepted_count);
}

// Records producer and consumer fault snapshots after bounded release.
TEST(OutputChannelLongRunTest, FaultSnapshotsRemainSingleAndBounded) {
  OutputChannel producer_channel;
  for (std::size_t index = 0; index < OutputChannel::kEventCapacity; ++index) {
    ASSERT_TRUE(producer_channel.enqueueEvent(SessionStarted{index + 1U}));
  }
  EXPECT_FALSE(producer_channel.enqueueEvent(SessionStarted{9U}));
  const auto producer_fault = producer_channel.adapterFaultSnapshot();
  ASSERT_TRUE(producer_fault.first_fault.has_value());
  EXPECT_EQ(
      producer_fault.first_fault->reason,
      AdapterFaultReason::kEventFifoOverflow);
  EXPECT_TRUE(producer_fault.pending);
  EXPECT_TRUE(producer_fault.all_inputs_closed);

  auto consumer_channel = std::make_shared<OutputChannel>();
  ASSERT_TRUE(consumer_channel->enqueueResult(takePublicLease()));
  ASSERT_TRUE(consumer_channel->enqueueEvent(SessionStarted{2U}));
  auto sink = std::make_shared<ScriptedSink>();
  sink->failResultAt(ResultSink::kPcdAppendOrSegmentWriteCommit);
  OutputWorker worker(consumer_channel, sink);
  ASSERT_TRUE(worker.start());
  ASSERT_TRUE(worker.waitUntilFinished(
      std::chrono::duration_cast<std::chrono::milliseconds>(
          kOutputWorkerTestTimeout)));
  worker.join();
  const auto consumer_fault = worker.terminalSnapshot();
  EXPECT_TRUE(consumer_fault.consumer_faulted);
  EXPECT_TRUE(consumer_fault.partial_output);
  EXPECT_TRUE(consumer_fault.incomplete_sink_side_effect_possible);
  EXPECT_EQ(consumer_fault.released.counts.control_events, 1U);

  recordMetric("producer_fault_slots", producer_fault.first_fault ? 1U : 0U);
  recordMetric("consumer_fault_partial", consumer_fault.partial_output ? 1U : 0U);
  recordMetric(
      "consumer_fault_incomplete_sink",
      consumer_fault.incomplete_sink_side_effect_possible ? 1U : 0U);
  recordMetric(
      "consumer_fault_released_events",
      consumer_fault.released.counts.control_events);
}

// Verifies each lifecycle cycle owns a fresh node and fresh core instance.
TEST(OutputChannelLongRunTest, ReconstructsFreshNodeAndCoreInstances) {
  const auto context = makeLongRunContext();
  const auto options = makeLongRunNodeOptions(context);
  const auto rss_before = readResidentBytes();
  ASSERT_TRUE(rss_before.has_value());
  for (std::size_t cycle = 0; cycle < kFreshNodeCycles; ++cycle) {
    auto node = std::make_shared<FastLioNode>(options);
    node->stop();
    node.reset();
  }
  const auto rss_after = readResidentBytes();
  ASSERT_TRUE(rss_after.has_value());
  EXPECT_TRUE(context->shutdown("fresh node/core long-run test complete"));
  recordMetric("fresh_node_core_cycles", kFreshNodeCycles);
  recordMetric("node_rss_before_bytes", *rss_before);
  recordMetric("node_rss_after_bytes", *rss_after);
}

}  // namespace
