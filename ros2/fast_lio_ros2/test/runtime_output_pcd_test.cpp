#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <memory>
#include <string>
#include <vector>

#include "runtime_output_test_support.hpp"

namespace fast_lio {
namespace ros2 {
namespace test {
namespace {

// Commits one retained result through the PCD sink.
RuntimeOutputStatus consumePcdResult(
    RuntimeOutput& output,
    const core::FrameResult& result,
    std::uint64_t sequence) {
  const FrameMessages messages = makeRuntimeMessages(result);
  if (output.prepareResult(result, messages, sequence) !=
      RuntimeOutputStatus::kSuccess) {
    return RuntimeOutputStatus::kPreparationFailed;
  }
  if (output.commitRetainedResult() != RuntimeOutputStatus::kSuccess) {
    return RuntimeOutputStatus::kInvalidResult;
  }
  return output.appendPcd(result);
}

// Returns only PCD filenames opened by the memory boundary.
std::vector<std::string> pcdNames(const MemoryFileFactory& files) {
  std::vector<std::string> names;
  for (const auto& path : files.openedPaths()) {
    if (path.extension() == ".pcd") {
      names.push_back(path.filename().string());
    }
  }
  return names;
}

TEST(RuntimeOutputPcdTest, FlushesFiniteIntervalsAndRestartsNamesPerSession) {
  TemporaryOutputRoot root;
  auto files = std::make_shared<MemoryFileFactory>();
  auto output = makeRuntimeOutput(root.path(), files, false, false, true, 2);
  ASSERT_EQ(output->resetSession(1), RuntimeOutputStatus::kSuccess);
  std::vector<core::PointCloudView::Point> points(1);

  EXPECT_EQ(
      consumePcdResult(*output, makeRuntimeResult(1, 11.0, points), 1),
      RuntimeOutputStatus::kSuccess);
  EXPECT_TRUE(pcdNames(*files).empty());
  EXPECT_EQ(
      consumePcdResult(*output, makeRuntimeResult(1, 12.0, points), 2),
      RuntimeOutputStatus::kSuccess);
  EXPECT_EQ(pcdNames(*files), std::vector<std::string>{"scans_1_1.pcd"});
  EXPECT_EQ(output->snapshot().pcd_segment_frame_count, 0U);

  EXPECT_EQ(
      consumePcdResult(*output, makeRuntimeResult(1, 13.0, points), 3),
      RuntimeOutputStatus::kSuccess);
  EXPECT_EQ(output->flushPcdSegment(), RuntimeOutputStatus::kSuccess);
  ASSERT_EQ(output->closeSession(1), RuntimeOutputStatus::kSuccess);
  ASSERT_EQ(output->resetSession(2), RuntimeOutputStatus::kSuccess);
  EXPECT_EQ(
      consumePcdResult(*output, makeRuntimeResult(2, 21.0, points), 4),
      RuntimeOutputStatus::kSuccess);
  EXPECT_EQ(output->flushPcdSegment(), RuntimeOutputStatus::kSuccess);
  EXPECT_EQ(
      pcdNames(*files),
      (std::vector<std::string>{
          "scans_1_1.pcd", "scans_1_2.pcd", "scans_2_1.pcd"}));
}

TEST(RuntimeOutputPcdTest, FlushesBeforeAppendThatWouldExceedPointBudget) {
  TemporaryOutputRoot root;
  auto files = std::make_shared<MemoryFileFactory>();
  auto output = makeRuntimeOutput(root.path(), files, false, false, true, 100);
  ASSERT_EQ(output->resetSession(1), RuntimeOutputStatus::kSuccess);
  std::vector<core::PointCloudView::Point> first(600000);
  std::vector<core::PointCloudView::Point> second(500000);

  EXPECT_EQ(
      consumePcdResult(*output, makeRuntimeResult(1, 11.0, first), 1),
      RuntimeOutputStatus::kSuccess);
  EXPECT_EQ(
      consumePcdResult(*output, makeRuntimeResult(1, 12.0, second), 2),
      RuntimeOutputStatus::kSuccess);
  RuntimeOutputSnapshot snapshot = output->snapshot();
  EXPECT_EQ(snapshot.pcd_written_segment_count, 1U);
  EXPECT_EQ(snapshot.pcd_segment_frame_count, 1U);
  EXPECT_EQ(snapshot.pcd_segment_point_count, 500000U);
  EXPECT_EQ(output->flushPcdSegment(), RuntimeOutputStatus::kSuccess);
  EXPECT_EQ(
      pcdNames(*files),
      (std::vector<std::string>{"scans_1_1.pcd", "scans_1_2.pcd"}));
}

TEST(RuntimeOutputPcdTest, EnforcesFrameAndPointBounds) {
  TemporaryOutputRoot root;
  auto files = std::make_shared<MemoryFileFactory>();
  auto output = makeRuntimeOutput(root.path(), files, false, false, true, 100);
  ASSERT_EQ(output->resetSession(1), RuntimeOutputStatus::kSuccess);
  const std::vector<core::PointCloudView::Point> empty;
  for (std::uint64_t index = 1;
       index <= RuntimeOutput::kMaximumPcdFrames;
       ++index) {
    ASSERT_EQ(
        consumePcdResult(
            *output, makeRuntimeResult(1, 10.0 + index, empty), index),
        RuntimeOutputStatus::kSuccess);
  }
  EXPECT_EQ(output->snapshot().pcd_written_segment_count, 1U);

  std::vector<core::PointCloudView::Point> oversized(
      RuntimeOutput::kMaximumPcdPoints + 1U);
  const auto result = makeRuntimeResult(1, 200.0, oversized);
  EXPECT_EQ(
      consumePcdResult(*output, result, 101),
      RuntimeOutputStatus::kPcdFramePointLimit);
  EXPECT_EQ(output->snapshot().pcd_segment_frame_count, 0U);
}

TEST(RuntimeOutputPcdTest, ReportsPcdOpenWriteAndFlushFailureWithoutCommit) {
  TemporaryOutputRoot root;
  std::vector<core::PointCloudView::Point> points(1);

  for (int failure = 0; failure < 3; ++failure) {
    auto files = std::make_shared<MemoryFileFactory>();
    auto output = makeRuntimeOutput(root.path(), files, false, false, true, 1);
    ASSERT_EQ(output->resetSession(1), RuntimeOutputStatus::kSuccess);
    if (failure == 0) {
      files->failNextOpen();
    } else if (failure == 1) {
      files->failNextWrite();
    } else {
      files->failNextFlush();
    }
    EXPECT_EQ(
        consumePcdResult(*output, makeRuntimeResult(1, 11.0, points), 1),
        RuntimeOutputStatus::kPcdWriteFailed);
    const RuntimeOutputSnapshot snapshot = output->snapshot();
    EXPECT_EQ(snapshot.pcd_written_segment_count, 0U);
    EXPECT_EQ(snapshot.pcd_segment_frame_count, 1U);
    EXPECT_EQ(snapshot.pcd_segment_point_count, 1U);
  }
}

TEST(RuntimeOutputPcdTest, NativeWriterPreservesAllEightPointFields) {
  TemporaryOutputRoot root;
  RuntimeOutputOptions options;
  options.output_directory = root.path().string();
  options.pcd_enabled = true;
  options.pcd_interval = 1;
  RuntimeOutputStatus status = RuntimeOutputStatus::kInvalidConfiguration;
  auto output = RuntimeOutput::create(
      options, makeNativeRuntimeFileFactory(), status);
  ASSERT_NE(output, nullptr);
  ASSERT_EQ(status, RuntimeOutputStatus::kSuccess);
  ASSERT_EQ(output->resetSession(1), RuntimeOutputStatus::kSuccess);

  std::vector<core::PointCloudView::Point> points(1);
  points[0].x = 1.0F;
  points[0].y = 2.0F;
  points[0].z = 3.0F;
  points[0].intensity = 4.0F;
  points[0].normal_x = 5.0F;
  points[0].normal_y = 6.0F;
  points[0].normal_z = 7.0F;
  points[0].curvature = 8.0F;
  ASSERT_EQ(
      consumePcdResult(*output, makeRuntimeResult(1, 11.0, points), 1),
      RuntimeOutputStatus::kSuccess);

  const std::filesystem::path path =
      root.path() / "PCD" / "scans_1_1.pcd";
  std::ifstream input(path, std::ios::binary);
  ASSERT_TRUE(input.good());
  const std::string bytes{
      std::istreambuf_iterator<char>(input),
      std::istreambuf_iterator<char>()};
  const std::string marker = "DATA binary\n";
  const std::size_t payload = bytes.find(marker);
  ASSERT_NE(payload, std::string::npos);
  EXPECT_NE(
      bytes.find(
          "FIELDS x y z intensity normal_x normal_y normal_z curvature\n"),
      std::string::npos);
  ASSERT_EQ(bytes.size() - payload - marker.size(), 8U * sizeof(float));
  std::array<float, 8> values{};
  std::copy_n(
      bytes.data() + payload + marker.size(),
      values.size() * sizeof(float),
      reinterpret_cast<char*>(values.data()));
  EXPECT_EQ(values, (std::array<float, 8>{1, 2, 3, 4, 5, 6, 7, 8}));
}

}  // namespace
}  // namespace test
}  // namespace ros2
}  // namespace fast_lio
