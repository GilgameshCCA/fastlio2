#include "fast_lio_node.hpp"
#include "node_test_support.hpp"

#include <gtest/gtest.h>

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <unistd.h>

#include <rclcpp/rclcpp.hpp>

namespace {

using fast_lio::core::CoreLifecycle;
using fast_lio::core::FastLioCore;
using fast_lio::core::StartResult;
using fast_lio::core::StartStatus;
using fast_lio::ros2::FastLioNode;
using fast_lio::ros2::TerminationKind;
using fast_lio::ros2::test::NodeTestRoot;
using fast_lio::ros2::test::makeFaultNodeTestOptions;
using fast_lio::ros2::test::makeNodeTestContext;
using fast_lio::ros2::test::makeNodeTestOptions;
using fast_lio::ros2::test::startCoreWithEventOverflow;

/** Releases a fixed number of lifecycle callers at one barrier. */
class LifecycleGate {
 public:
  // Stores the exact number of callers that must arrive.
  explicit LifecycleGate(std::size_t participants)
      : participants_(participants) {}

  // Blocks one caller until every lifecycle caller is ready.
  void arriveAndWait() {
    std::unique_lock<std::mutex> lock(mutex_);
    ++arrived_;
    if (arrived_ == participants_) {
      released_ = true;
      condition_.notify_all();
    }
    condition_.wait(lock, [this] { return released_; });
  }

 private:
  const std::size_t participants_;
  std::size_t arrived_ = 0;
  bool released_ = false;
  std::mutex mutex_;
  std::condition_variable condition_;
};

// Verifies temporary output roots are unique across processes and instances.
TEST(NodeLifecycleTest, UsesProcessUniqueTemporaryOutputRoots) {
  NodeTestRoot first;
  NodeTestRoot second;
  const std::string process_prefix =
      "fast_lio_node_test_" + std::to_string(::getpid()) + "_";

  EXPECT_NE(first.path(), second.path());
  EXPECT_EQ(first.path().filename().string().find(process_prefix), 0U);
  EXPECT_EQ(second.path().filename().string().find(process_prefix), 0U);
}

// Verifies configuration failure unwinds construction before any start call.
TEST(NodeLifecycleTest, RejectsInvalidConfigurationBeforeCoreStart) {
  NodeTestRoot root;
  const auto context = makeNodeTestContext();
  auto options = makeNodeTestOptions(
      context,
      root,
      {rclcpp::Parameter("pcd_save/interval", std::int64_t{-1})});
  std::atomic<int> start_calls{0};
  FastLioNode::CoreStartFunction track_start =
      [&start_calls](FastLioCore& core) {
        start_calls.fetch_add(1, std::memory_order_relaxed);
        return core.start();
      };

  EXPECT_THROW(
      std::make_shared<FastLioNode>(options, track_start),
      std::invalid_argument);
  EXPECT_EQ(start_calls.load(std::memory_order_relaxed), 0);
  EXPECT_TRUE(context->is_valid());
  EXPECT_TRUE(context->shutdown("invalid configuration test complete"));
}

// Verifies core-only validation cannot truncate files from an earlier run.
TEST(NodeLifecycleTest, PreservesRuntimeFilesWhenCoreConfigurationIsInvalid) {
  NodeTestRoot root;
  const std::filesystem::path log_directory = root.path() / "Log";
  std::filesystem::create_directories(log_directory);
  const std::array<std::filesystem::path, 3> files{{
      log_directory / "mat_pre.txt",
      log_directory / "mat_out.txt",
      log_directory / "dbg.txt"}};
  const std::string sentinel = "previous-run-sentinel\n";
  for (const auto& file : files) {
    std::ofstream stream(file);
    ASSERT_TRUE(stream.is_open());
    stream << sentinel;
    ASSERT_TRUE(stream.good());
  }

  const auto context = makeNodeTestContext();
  const auto options = makeNodeTestOptions(
      context,
      root,
      {rclcpp::Parameter("preprocess/scan_line", std::int64_t{0})});
  EXPECT_THROW(
      std::make_shared<FastLioNode>(options),
      std::invalid_argument);

  for (const auto& file : files) {
    std::ifstream stream(file);
    ASSERT_TRUE(stream.is_open());
    const std::string content{
        std::istreambuf_iterator<char>(stream),
        std::istreambuf_iterator<char>()};
    EXPECT_EQ(content, sentinel) << file;
  }
  EXPECT_TRUE(context->is_valid());
  EXPECT_TRUE(context->shutdown("core configuration test complete"));
}

// Verifies a core start failure unwinds the node and does not poison retry.
TEST(NodeLifecycleTest, RollsBackInjectedCoreStartFailure) {
  NodeTestRoot root;
  const auto context = makeNodeTestContext();
  const auto options = makeNodeTestOptions(context, root);
  FastLioNode::CoreStartFunction fail_start =
      [](FastLioCore&) {
        return StartResult{
            StartStatus::kResourceFailure,
            CoreLifecycle::kCreated,
            std::nullopt};
      };

  EXPECT_THROW(
      std::make_shared<FastLioNode>(options, fail_start),
      std::runtime_error);
  auto retry = std::make_shared<FastLioNode>(options);
  retry->stop();
  retry.reset();
  EXPECT_TRUE(context->shutdown("core start rollback test complete"));
}

// Verifies real executor shutdown races with repeated node stop safely.
TEST(NodeLifecycleTest, StopsNoInputExecutorConcurrentlyAndRepeatedly) {
  NodeTestRoot root;
  const auto context = makeNodeTestContext();
  auto node = std::make_shared<FastLioNode>(
      makeNodeTestOptions(context, root));
  rclcpp::ExecutorOptions executor_options;
  executor_options.context = context;
  rclcpp::executors::SingleThreadedExecutor executor(executor_options);
  executor.add_node(node);

  std::thread spinner([&executor] { executor.spin(); });
  constexpr std::size_t kStopperCount = 4;
  LifecycleGate gate(kStopperCount + 1);
  std::vector<std::thread> stoppers;
  stoppers.reserve(kStopperCount);
  for (std::size_t index = 0; index < kStopperCount; ++index) {
    stoppers.emplace_back([&node, &gate] {
      gate.arriveAndWait();
      node->stop();
      node->stop();
    });
  }
  std::thread context_shutdown([&context, &gate] {
    gate.arriveAndWait();
    context->shutdown("concurrent lifecycle test");
  });

  for (auto& stopper : stoppers) {
    stopper.join();
  }
  context_shutdown.join();
  spinner.join();
  node->stop();
  const auto terminal = node->terminalSnapshot();
  ASSERT_TRUE(terminal.primary_cause.has_value());
  EXPECT_TRUE(
      terminal.primary_cause->kind == TerminationKind::kNodeRequested ||
      terminal.primary_cause->kind == TerminationKind::kExternalContext);
  EXPECT_TRUE(terminal.finished);
  EXPECT_TRUE(terminal.success);
  EXPECT_FALSE(terminal.consumer_faulted);
  executor.remove_node(node);
  node.reset();
  EXPECT_FALSE(context->is_valid());
}

// Verifies a real core event overflow wakes the executor without SIGINT.
TEST(NodeLifecycleTest, AdapterFaultAutomaticallyShutsDownNodeContext) {
  NodeTestRoot root;
  const auto context = makeNodeTestContext();
  auto node = std::make_shared<FastLioNode>(
      makeFaultNodeTestOptions(context, root),
      startCoreWithEventOverflow);
  rclcpp::ExecutorOptions executor_options;
  executor_options.context = context;
  rclcpp::executors::SingleThreadedExecutor executor(executor_options);
  executor.add_node(node);
  std::thread spinner([&executor] { executor.spin(); });

  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(10);
  while (context->is_valid() &&
         std::chrono::steady_clock::now() < deadline) {
    std::this_thread::yield();
  }
  EXPECT_FALSE(context->is_valid());
  spinner.join();
  node->stop();
  const auto terminal = node->terminalSnapshot();
  ASSERT_TRUE(terminal.primary_cause.has_value());
  EXPECT_EQ(terminal.primary_cause->kind, TerminationKind::kAdapterFault);
  EXPECT_FALSE(terminal.success);
  EXPECT_FALSE(node->successful());
  executor.remove_node(node);
}

}  // namespace
