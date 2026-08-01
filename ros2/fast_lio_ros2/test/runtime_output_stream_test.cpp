#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "runtime_output_test_support.hpp"

namespace fast_lio {
namespace ros2 {
namespace test {
namespace {

constexpr double kPi = 3.14159265358979323846;

// Returns the number of newline-terminated records in one payload.
std::size_t lineCount(const std::string& text) {
  return static_cast<std::size_t>(
      std::count(text.begin(), text.end(), '\n'));
}

// Returns whitespace-delimited numeric fields from one state row.
std::vector<double> numericFields(const std::string& row) {
  std::istringstream input(row);
  std::vector<double> fields;
  double value = 0.0;
  while (input >> value) {
    fields.push_back(value);
  }
  return fields;
}

// Runs every runtime-owned result commit in frozen sink order.
void consumeStreamedResult(
    RuntimeOutput& output,
    const core::FrameResult& result,
    std::uint64_t sequence) {
  const FrameMessages messages = makeRuntimeMessages(result);
  ASSERT_EQ(
      output.prepareResult(result, messages, sequence),
      RuntimeOutputStatus::kSuccess);
  ASSERT_EQ(output.commitRetainedResult(), RuntimeOutputStatus::kSuccess);
  if ((output.preparedResult().enabled_sink_mask & (1U << 4U)) != 0U) {
    ASSERT_EQ(output.commitPath(), RuntimeOutputStatus::kSuccess);
  }
  ASSERT_EQ(output.appendPcd(result), RuntimeOutputStatus::kSuccess);
  ASSERT_EQ(output.writePreState(), RuntimeOutputStatus::kSuccess);
  ASSERT_EQ(output.writePostState(), RuntimeOutputStatus::kSuccess);
  ASSERT_EQ(output.writePosition(), RuntimeOutputStatus::kSuccess);
  ASSERT_EQ(output.writeTiming(), RuntimeOutputStatus::kSuccess);
}

TEST(RuntimeOutputStreamTest, CreatesOnlyFrozenFilesAndStreamsRowsInOrder) {
  TemporaryOutputRoot root;
  auto files = std::make_shared<MemoryFileFactory>();
  auto output = makeRuntimeOutput(root.path(), files, false, true, false, 50);
  ASSERT_EQ(output->resetSession(1), RuntimeOutputStatus::kSuccess);

  std::vector<core::PointCloudView::Point> points(3);
  auto first = makeRuntimeResult(1, 11.0, points);
  first.timings.total_seconds = 1.0;
  first.post_update_state.orientation_quaternion = {
      0.0, 0.0, std::sin(kPi / 4.0), std::cos(kPi / 4.0)};
  first.post_update_state.rotation = {
      0.0, -1.0, 0.0,
      1.0, 0.0, 0.0,
      0.0, 0.0, 1.0};
  consumeStreamedResult(*output, first, 1);

  auto second = makeRuntimeResult(1, 12.0, points);
  second.timings.total_seconds = 2.0;
  consumeStreamedResult(*output, second, 2);
  auto third = makeRuntimeResult(1, 16.0, points);
  third.timings.total_seconds = 6.0;
  consumeStreamedResult(*output, third, 6);

  const std::filesystem::path log = root.path() / "Log";
  const std::string& pre = files->text(log / "mat_pre.txt");
  const std::string& post = files->text(log / "mat_out.txt");
  const std::string& position = files->text(log / "pos_log.txt");
  const std::string& timing = files->text(log / "fast_lio_time_log.csv");
  EXPECT_EQ(lineCount(pre), 3U);
  EXPECT_EQ(lineCount(post), 3U);
  EXPECT_EQ(lineCount(position), 3U);
  EXPECT_EQ(lineCount(timing), 4U);
  EXPECT_TRUE(files->text(log / "dbg.txt").empty());

  std::istringstream pre_rows(pre);
  std::string first_pre;
  std::string second_pre;
  ASSERT_TRUE(static_cast<bool>(std::getline(pre_rows, first_pre)));
  ASSERT_TRUE(static_cast<bool>(std::getline(pre_rows, second_pre)));
  const std::vector<double> first_fields = numericFields(first_pre);
  const std::vector<double> second_fields = numericFields(second_pre);
  ASSERT_EQ(first_fields.size(), 25U);
  ASSERT_EQ(second_fields.size(), 25U);
  EXPECT_DOUBLE_EQ(first_fields[0], 1.0);
  EXPECT_DOUBLE_EQ(first_fields[1], 0.0);
  EXPECT_NEAR(second_fields[3], 90.0, 0.1);
  EXPECT_EQ(numericFields(post.substr(0, post.find('\n'))).size(), 26U);
  EXPECT_EQ(
      numericFields(position.substr(0, position.find('\n'))).size(),
      25U);

  const RuntimeOutputSnapshot snapshot = output->snapshot();
  EXPECT_EQ(snapshot.timing_row_count, 3U);
  EXPECT_EQ(snapshot.pre_state_row_count, 3U);
  EXPECT_EQ(snapshot.post_state_row_count, 3U);
  EXPECT_EQ(snapshot.position_row_count, 3U);
  EXPECT_DOUBLE_EQ(snapshot.session_average_total_seconds, 3.0);
  EXPECT_EQ(snapshot.last_delivery_sequence, 6U);
}

TEST(RuntimeOutputStreamTest, DisabledPositionLoggingKeepsOptionalFilesAbsent) {
  TemporaryOutputRoot root;
  auto files = std::make_shared<MemoryFileFactory>();
  auto output = makeRuntimeOutput(root.path(), files, false, false, false, 50);
  ASSERT_NE(output, nullptr);
  const auto& opened = files->openedPaths();
  ASSERT_EQ(opened.size(), 3U);
  EXPECT_EQ(opened[0].filename(), "mat_pre.txt");
  EXPECT_EQ(opened[1].filename(), "mat_out.txt");
  EXPECT_EQ(opened[2].filename(), "dbg.txt");
}

TEST(RuntimeOutputStreamTest, RejectsInvalidIntervalBeforeOpeningFiles) {
  TemporaryOutputRoot root;
  auto files = std::make_shared<MemoryFileFactory>();
  RuntimeOutputOptions options;
  options.output_directory = root.path().string();
  options.pcd_enabled = true;
  options.pcd_interval = -1;
  RuntimeOutputStatus status = RuntimeOutputStatus::kSuccess;
  EXPECT_EQ(RuntimeOutput::create(options, files, status), nullptr);
  EXPECT_EQ(status, RuntimeOutputStatus::kInvalidConfiguration);
  EXPECT_TRUE(files->openedPaths().empty());
}

TEST(RuntimeOutputStreamTest, ReportsOpenWriteAndFlushFailuresWithoutRetry) {
  TemporaryOutputRoot root;
  auto open_files = std::make_shared<MemoryFileFactory>();
  open_files->failNextOpen();
  RuntimeOutputOptions options;
  options.output_directory = root.path().string();
  RuntimeOutputStatus status = RuntimeOutputStatus::kSuccess;
  EXPECT_EQ(RuntimeOutput::create(options, open_files, status), nullptr);
  EXPECT_EQ(status, RuntimeOutputStatus::kFileOpenFailed);
  EXPECT_EQ(open_files->openedPaths().size(), 1U);

  auto files = std::make_shared<MemoryFileFactory>();
  auto output = makeRuntimeOutput(root.path(), files, false, false, false, 50);
  ASSERT_EQ(output->resetSession(1), RuntimeOutputStatus::kSuccess);
  const std::vector<core::PointCloudView::Point> points;
  const auto result = makeRuntimeResult(1, 11.0, points);
  ASSERT_EQ(
      output->prepareResult(result, makeRuntimeMessages(result), 1),
      RuntimeOutputStatus::kSuccess);
  ASSERT_EQ(output->commitRetainedResult(), RuntimeOutputStatus::kSuccess);
  files->failNextWrite();
  EXPECT_EQ(output->writePreState(), RuntimeOutputStatus::kFileWriteFailed);
  EXPECT_EQ(output->snapshot().pre_state_row_count, 0U);

  files->failNextFlush();
  EXPECT_EQ(output->flushRuntimeFiles(), RuntimeOutputStatus::kFileFlushFailed);
}

TEST(RuntimeOutputStreamTest,
     DroppedSequenceGapsAdvanceNoDerivedGateAndSessionResetIsLocal) {
  TemporaryOutputRoot root;
  auto files = std::make_shared<MemoryFileFactory>();
  auto output = makeRuntimeOutput(root.path(), files, true, true, true, 50);
  ASSERT_EQ(output->resetSession(1), RuntimeOutputStatus::kSuccess);
  std::vector<core::PointCloudView::Point> points(1);

  for (std::uint64_t index = 1; index <= 9; ++index) {
    auto result = makeRuntimeResult(1, 10.0 + index, points);
    result.timings.total_seconds = 1.0;
    consumeStreamedResult(*output, result, index);
  }
  auto retained_after_drop = makeRuntimeResult(1, 20.0, points);
  retained_after_drop.timings.total_seconds = 6.0;
  consumeStreamedResult(*output, retained_after_drop, 110);

  RuntimeOutputSnapshot snapshot = output->snapshot();
  EXPECT_EQ(snapshot.session_retained_result_count, 10U);
  EXPECT_EQ(snapshot.path_pose_count, 1U);
  EXPECT_EQ(snapshot.pcd_segment_frame_count, 10U);
  EXPECT_EQ(snapshot.timing_row_count, 10U);
  EXPECT_EQ(snapshot.last_delivery_sequence, 110U);
  EXPECT_DOUBLE_EQ(snapshot.session_average_total_seconds, 1.5);

  ASSERT_EQ(output->flushPcdSegment(), RuntimeOutputStatus::kSuccess);
  ASSERT_EQ(output->flushRuntimeFiles(), RuntimeOutputStatus::kSuccess);
  ASSERT_EQ(output->closeSession(1), RuntimeOutputStatus::kSuccess);
  ASSERT_EQ(output->resetSession(2), RuntimeOutputStatus::kSuccess);
  auto next_session = makeRuntimeResult(2, 21.0, points);
  next_session.timings.total_seconds = 8.0;
  consumeStreamedResult(*output, next_session, 111);
  snapshot = output->snapshot();
  EXPECT_EQ(snapshot.session_retained_result_count, 1U);
  EXPECT_EQ(snapshot.path_pose_count, 0U);
  EXPECT_EQ(snapshot.pcd_segment_frame_count, 1U);
  EXPECT_DOUBLE_EQ(snapshot.session_average_total_seconds, 8.0);
  EXPECT_EQ(snapshot.process_retained_result_count, 11U);
  EXPECT_EQ(snapshot.last_delivery_sequence, 111U);
}

}  // namespace
}  // namespace test
}  // namespace ros2
}  // namespace fast_lio
