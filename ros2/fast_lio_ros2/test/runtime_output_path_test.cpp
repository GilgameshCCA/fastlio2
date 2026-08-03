#include <gtest/gtest.h>

#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>
#include <vector>

#include "runtime_output_test_support.hpp"

namespace fast_lio {
namespace ros2 {
namespace test {
namespace {

// Prepares and commits one retained result, including a gated Path commit.
bool consumePathCandidate(
    RuntimeOutput& output,
    const core::FrameResult& result,
    std::uint64_t sequence) {
  const FrameMessages messages = makeRuntimeMessages(result);
  EXPECT_EQ(
      output.prepareResult(result, messages, sequence),
      RuntimeOutputStatus::kSuccess);
  const bool path_enabled =
      (output.preparedResult().enabled_sink_mask & (1U << 4U)) != 0U;
  EXPECT_EQ(output.commitRetainedResult(), RuntimeOutputStatus::kSuccess);
  if (path_enabled) {
    EXPECT_EQ(output.commitPath(), RuntimeOutputStatus::kSuccess);
  }
  return path_enabled;
}

TEST(RuntimeOutputPathTest, ResolvesConfiguredRosHomeAndWorkingRoots) {
  const std::filesystem::path working = "/tmp/phase5_working";
  EXPECT_EQ(
      resolveRuntimeOutputRoot("relative/out", std::nullopt, working),
      std::filesystem::absolute(working / "relative/out"));
  EXPECT_EQ(
      resolveRuntimeOutputRoot("", std::string("/tmp/ros_home"), working),
      std::filesystem::path("/tmp/ros_home/fast_lio"));
  EXPECT_EQ(
      resolveRuntimeOutputRoot("", std::nullopt, working),
      std::filesystem::path("/tmp/phase5_working/fast_lio"));
}

TEST(RuntimeOutputPathTest, GatesEveryTenthRetainedResultAndPublishesValues) {
  TemporaryOutputRoot root;
  auto files = std::make_shared<MemoryFileFactory>();
  auto output = makeRuntimeOutput(root.path(), files, true, false, false, 50);
  ASSERT_EQ(output->resetSession(1), RuntimeOutputStatus::kSuccess);

  const std::vector<core::PointCloudView::Point> points;
  for (std::uint64_t index = 1; index <= 9; ++index) {
    const auto result = makeRuntimeResult(1, 10.0 + index, points);
    EXPECT_FALSE(consumePathCandidate(*output, result, index));
  }
  const auto tenth = makeRuntimeResult(1, 20.0, points);
  ASSERT_TRUE(consumePathCandidate(*output, tenth, 10));

  const auto& path = output->preparedResult().path;
  ASSERT_NE(path, nullptr);
  ASSERT_EQ(path->poses.size(), 1U);
  EXPECT_EQ(path->header.frame_id, "camera_init");
  EXPECT_EQ(path->header.stamp.sec, 7);
  EXPECT_EQ(path->poses[0].header.stamp.sec, 20);
  EXPECT_DOUBLE_EQ(path->poses[0].pose.position.x, 20.0);
  EXPECT_DOUBLE_EQ(path->poses[0].pose.orientation.w, 1.0);
}

TEST(RuntimeOutputPathTest, KeepsLatestThousandPosesAndResetsPerSession) {
  TemporaryOutputRoot root;
  auto files = std::make_shared<MemoryFileFactory>();
  auto output = makeRuntimeOutput(root.path(), files, true, false, false, 50);
  ASSERT_EQ(output->resetSession(1), RuntimeOutputStatus::kSuccess);

  const std::vector<core::PointCloudView::Point> points;
  for (std::uint64_t index = 1; index <= 10010; ++index) {
    const auto result = makeRuntimeResult(
        1, 10.0 + static_cast<double>(index), points);
    consumePathCandidate(*output, result, index);
  }
  RuntimeOutputSnapshot snapshot = output->snapshot();
  EXPECT_EQ(snapshot.session_retained_result_count, 10010U);
  EXPECT_EQ(snapshot.path_pose_count, RuntimeOutput::kMaximumPathPoses);
  const auto& path = output->preparedResult().path;
  ASSERT_NE(path, nullptr);
  ASSERT_EQ(path->poses.size(), 1000U);
  EXPECT_DOUBLE_EQ(path->poses.front().pose.position.x, 30.0);
  EXPECT_DOUBLE_EQ(path->poses.back().pose.position.x, 10020.0);
  EXPECT_EQ(
      snapshot.path_pose_capacity, RuntimeOutput::kMaximumPathPoses);
  EXPECT_EQ(
      snapshot.prepared_path_pose_capacity,
      RuntimeOutput::kMaximumPathPoses);

  ASSERT_EQ(output->closeSession(1), RuntimeOutputStatus::kSuccess);
  ASSERT_EQ(output->resetSession(2), RuntimeOutputStatus::kSuccess);
  for (std::uint64_t index = 1; index <= 9; ++index) {
    const auto result = makeRuntimeResult(2, 20.0 + index, points);
    EXPECT_FALSE(consumePathCandidate(*output, result, 10010 + index));
  }
  EXPECT_EQ(output->snapshot().path_pose_count, 0U);
  EXPECT_EQ(
      output->snapshot().path_pose_capacity,
      RuntimeOutput::kMaximumPathPoses);
  EXPECT_EQ(
      output->snapshot().prepared_path_pose_capacity,
      RuntimeOutput::kMaximumPathPoses);
  const auto tenth = makeRuntimeResult(2, 30.0, points);
  EXPECT_TRUE(consumePathCandidate(*output, tenth, 10020));
  EXPECT_EQ(output->snapshot().path_pose_count, 1U);
}

TEST(RuntimeOutputPathTest, DeliveryGapsDoNotAdvanceRetainedGates) {
  TemporaryOutputRoot root;
  auto files = std::make_shared<MemoryFileFactory>();
  auto output = makeRuntimeOutput(root.path(), files, true, false, false, 50);
  ASSERT_EQ(output->resetSession(1), RuntimeOutputStatus::kSuccess);

  const std::vector<core::PointCloudView::Point> points;
  for (std::uint64_t index = 1; index <= 9; ++index) {
    const auto result = makeRuntimeResult(1, 10.0 + index, points);
    EXPECT_FALSE(consumePathCandidate(*output, result, index));
  }
  const auto retained_after_gap = makeRuntimeResult(1, 20.0, points);
  EXPECT_TRUE(consumePathCandidate(*output, retained_after_gap, 110));
  const RuntimeOutputSnapshot snapshot = output->snapshot();
  EXPECT_EQ(snapshot.session_retained_result_count, 10U);
  EXPECT_EQ(snapshot.process_retained_result_count, 10U);
  EXPECT_EQ(snapshot.last_delivery_sequence, 110U);
}

}  // namespace
}  // namespace test
}  // namespace ros2
}  // namespace fast_lio
