#include "output_channel.hpp"
#include "output_channel_test_access.hpp"

#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <future>
#include <optional>
#include <variant>

namespace {

using fast_lio::core::InputStatus;
using fast_lio::core::SessionStarted;
using fast_lio::core::TerminalFault;
using fast_lio::core::TerminalFaultReason;
using fast_lio::ros2::CancellationReason;
using fast_lio::ros2::ChannelCancellation;
using fast_lio::ros2::ChannelClosed;
using fast_lio::ros2::DdsLossEvidence;
using fast_lio::ros2::InputDiagnosticReason;
using fast_lio::ros2::InputDiagnosticsSnapshot;
using fast_lio::ros2::ImuConversionStatus;
using fast_lio::ros2::Mid360ConversionStatus;
using fast_lio::ros2::OrderedChannelItem;
using fast_lio::ros2::OutputChannel;
using fast_lio::ros2::QueuedControlEvent;
using fast_lio::ros2::test::OutputChannelTestAccess;

constexpr auto kTestTimeout = std::chrono::seconds(10);

// Returns one snapshot array position for a closed enum value.
template <typename Status>
std::size_t indexOf(Status status) {
  return static_cast<std::size_t>(status);
}

// Verifies latest-reason overwrite and dirty generations are one fixed slot.
TEST(OutputChannelDiagnosticsTest, MergesLatestReasonWithoutLosingGeneration) {
  OutputChannel channel;
  const auto initial = OutputChannelTestAccess::tryTakeDiagnostics(channel);
  ASSERT_TRUE(initial.has_value());
  EXPECT_EQ(initial->snapshot_generation, 1U);
  EXPECT_FALSE(initial->pending_reason.has_value());
  EXPECT_EQ(initial->lidar_dds_loss, DdsLossEvidence::kUnknown);
  EXPECT_EQ(initial->imu_dds_loss, DdsLossEvidence::kUnknown);
  EXPECT_FALSE(OutputChannelTestAccess::tryTakeDiagnostics(channel).has_value());

  ASSERT_TRUE(channel.updateLidarDiagnostics(
      Mid360ConversionStatus::kPointCountMismatch, std::nullopt));
  ASSERT_TRUE(channel.updateImuDiagnostics(
      ImuConversionStatus::kNonFiniteSpecificForce, std::nullopt));
  const auto merged = OutputChannelTestAccess::tryTakeDiagnostics(channel);
  ASSERT_TRUE(merged.has_value());
  EXPECT_EQ(merged->snapshot_generation, 3U);
  ASSERT_TRUE(merged->pending_reason.has_value());
  EXPECT_EQ(
      *merged->pending_reason,
      InputDiagnosticReason::kImuNonFiniteSpecificForce);
  EXPECT_EQ(merged->overwritten_reason_count, 1U);
  EXPECT_EQ(
      merged->lidar_adapter_counts[indexOf(
          Mid360ConversionStatus::kPointCountMismatch)],
      1U);
  EXPECT_EQ(
      merged->imu_adapter_counts[indexOf(
          ImuConversionStatus::kNonFiniteSpecificForce)],
      1U);

  ASSERT_TRUE(channel.updateLidarDiagnostics(
      Mid360ConversionStatus::kAccepted,
      InputStatus::kTransitioning));
  const auto next = OutputChannelTestAccess::tryTakeDiagnostics(channel);
  ASSERT_TRUE(next.has_value());
  EXPECT_EQ(next->snapshot_generation, 4U);
  ASSERT_TRUE(next->pending_reason.has_value());
  EXPECT_EQ(
      *next->pending_reason,
      InputDiagnosticReason::kLidarCoreInputNotAccepted);
  EXPECT_EQ(next->overwritten_reason_count, 1U);
}

// Verifies each frozen core status has an independent bounded counter group.
TEST(OutputChannelDiagnosticsTest, CountsAllCoreInputStatusGroups) {
  OutputChannel channel;
  ASSERT_TRUE(OutputChannelTestAccess::tryTakeDiagnostics(channel).has_value());
  const std::array<InputStatus, 6> statuses = {
      InputStatus::kAccepted,
      InputStatus::kRejected,
      InputStatus::kTransitioning,
      InputStatus::kNotRunning,
      InputStatus::kStopped,
      InputStatus::kTerminal};

  for (InputStatus status : statuses) {
    ASSERT_TRUE(channel.updateLidarDiagnostics(
        Mid360ConversionStatus::kAccepted, status));
    ASSERT_TRUE(channel.updateImuDiagnostics(
        ImuConversionStatus::kAccepted, status));
    ASSERT_TRUE(OutputChannelTestAccess::updateDiscontinuityDiagnostics(
        channel, status));
  }

  const auto snapshot = OutputChannelTestAccess::tryTakeDiagnostics(channel);
  ASSERT_TRUE(snapshot.has_value());
  for (InputStatus status : statuses) {
    EXPECT_EQ(snapshot->lidar_core_status_counts[indexOf(status)], 1U);
    EXPECT_EQ(snapshot->imu_core_status_counts[indexOf(status)], 1U);
    EXPECT_EQ(
        snapshot->discontinuity_core_status_counts[indexOf(status)], 1U);
  }
  EXPECT_EQ(
      snapshot->lidar_adapter_counts[indexOf(
          Mid360ConversionStatus::kAccepted)],
      statuses.size());
  EXPECT_EQ(
      snapshot->imu_adapter_counts[indexOf(
          ImuConversionStatus::kAccepted)],
      statuses.size());
}

// Verifies delivery gaps remain separate numeric evidence and close rejects.
TEST(OutputChannelDiagnosticsTest, TracksDeliveryGapsAndRejectsAfterClose) {
  OutputChannel channel;
  ASSERT_TRUE(OutputChannelTestAccess::tryTakeDiagnostics(channel).has_value());
  ASSERT_TRUE(OutputChannelTestAccess::addLidarDeliveryGap(channel, 4U));
  ASSERT_TRUE(OutputChannelTestAccess::addImuDeliveryGap(channel, 7U));
  const auto before_close = channel.diagnosticsSnapshot();
  EXPECT_EQ(before_close.lidar_delivery_gap, 4U);
  EXPECT_EQ(before_close.imu_delivery_gap, 7U);
  ASSERT_TRUE(before_close.pending_reason.has_value());
  EXPECT_EQ(
      *before_close.pending_reason,
      InputDiagnosticReason::kImuDeliveryGap);
  EXPECT_EQ(before_close.overwritten_reason_count, 1U);

  ASSERT_TRUE(channel.closeInputs());
  EXPECT_FALSE(OutputChannelTestAccess::addLidarDeliveryGap(channel, 1U));
  EXPECT_FALSE(channel.updateImuDiagnostics(
      ImuConversionStatus::kAccepted, InputStatus::kAccepted));
  const auto after_close = channel.diagnosticsSnapshot();
  EXPECT_EQ(after_close.snapshot_generation,
            before_close.snapshot_generation);
  EXPECT_EQ(after_close.lidar_delivery_gap, 4U);
  EXPECT_EQ(after_close.imu_delivery_gap, 7U);
  EXPECT_TRUE(after_close.input_closed);
}

// Verifies diagnostics never preempt an accepted ordered source.
TEST(OutputChannelDiagnosticsTest, ServicesDirtySnapshotOnlyAtOrderedIdle) {
  OutputChannel channel;
  ASSERT_TRUE(channel.enqueueEvent(SessionStarted{1U}));
  ASSERT_TRUE(channel.enqueueEvent(SessionStarted{2U}));
  EXPECT_FALSE(
      OutputChannelTestAccess::tryTakeDiagnostics(channel).has_value());

  for (std::uint64_t sequence = 1U; sequence <= 2U; ++sequence) {
    auto item = OutputChannelTestAccess::tryPopNextOrdered(channel);
    ASSERT_TRUE(item.has_value());
    ASSERT_TRUE(std::holds_alternative<QueuedControlEvent>(*item));
    EXPECT_EQ(
        std::get<QueuedControlEvent>(*item).delivery_sequence,
        sequence);
  }
  const auto diagnostic = OutputChannelTestAccess::tryTakeDiagnostics(channel);
  ASSERT_TRUE(diagnostic.has_value());
  EXPECT_EQ(diagnostic->snapshot_generation, 1U);

  ASSERT_TRUE(channel.enqueueEvent(SessionStarted{3U}));
  auto later = OutputChannelTestAccess::tryPopNextOrdered(channel);
  ASSERT_TRUE(later.has_value());
  EXPECT_EQ(
      std::get<QueuedControlEvent>(*later).delivery_sequence,
      3U);
}

// Verifies condition waiting wakes for work and for a closed empty channel.
TEST(OutputChannelDiagnosticsTest, WaitsWithoutPollingForDiagnosticAndClose) {
  OutputChannel diagnostic_channel;
  ASSERT_TRUE(OutputChannelTestAccess::tryTakeDiagnostics(
      diagnostic_channel).has_value());
  auto waiting_diagnostic = std::async(
      std::launch::async,
      [&diagnostic_channel] { return diagnostic_channel.waitForWork(); });
  ASSERT_TRUE(diagnostic_channel.updateLidarDiagnostics(
      Mid360ConversionStatus::kAccepted, InputStatus::kAccepted));
  ASSERT_EQ(
      waiting_diagnostic.wait_for(kTestTimeout),
      std::future_status::ready);
  auto diagnostic_work = waiting_diagnostic.get();
  ASSERT_TRUE(std::holds_alternative<InputDiagnosticsSnapshot>(
      diagnostic_work));
  EXPECT_EQ(
      std::get<InputDiagnosticsSnapshot>(diagnostic_work)
          .snapshot_generation,
      2U);

  OutputChannel close_channel;
  ASSERT_TRUE(
      OutputChannelTestAccess::tryTakeDiagnostics(close_channel).has_value());
  auto waiting_close = std::async(
      std::launch::async,
      [&close_channel] { return close_channel.waitForWork(); });
  ASSERT_TRUE(close_channel.closeInputs());
  ASSERT_EQ(waiting_close.wait_for(kTestTimeout), std::future_status::ready);
  EXPECT_TRUE(std::holds_alternative<ChannelClosed>(waiting_close.get()));
}

// Verifies cancellation prevents nonblocking callers from bypassing release.
TEST(OutputChannelDiagnosticsTest, CancellationBlocksDirectOrderedPop) {
  OutputChannel channel;
  ASSERT_TRUE(channel.enqueueEvent(SessionStarted{1U}));
  ASSERT_TRUE(channel.requestCancellation(CancellationReason::kNodeRequested));

  EXPECT_FALSE(OutputChannelTestAccess::tryPopNextOrdered(channel).has_value());
  const auto work = channel.waitForWork();
  ASSERT_TRUE(std::holds_alternative<ChannelCancellation>(work));
  EXPECT_EQ(
      std::get<ChannelCancellation>(work).reason,
      CancellationReason::kNodeRequested);

  const auto released = channel.closeAndReleasePending();
  EXPECT_EQ(released.counts.control_events, 1U);
}

// Verifies pending release preserves the earliest accepted terminal fault.
TEST(OutputChannelDiagnosticsTest, ReleaseKeepsEarliestTerminalFault) {
  OutputChannel channel;
  ASSERT_TRUE(channel.enqueueEvent(
      TerminalFault{1U, TerminalFaultReason::kMapCommit}));
  ASSERT_TRUE(channel.enqueueEvent(
      TerminalFault{2U, TerminalFaultReason::kInternalInvariant}));

  const auto released = channel.closeAndReleasePending();
  EXPECT_EQ(released.counts.control_events, 2U);
  ASSERT_TRUE(released.terminal_fault.has_value());
  EXPECT_EQ(released.terminal_fault->delivery_sequence, 1U);
  const auto& fault =
      std::get<TerminalFault>(released.terminal_fault->event);
  EXPECT_EQ(fault.session_id, 1U);
  EXPECT_EQ(fault.reason, TerminalFaultReason::kMapCommit);
}

}  // namespace
