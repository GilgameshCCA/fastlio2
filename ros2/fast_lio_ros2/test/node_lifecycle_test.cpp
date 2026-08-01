#include "fast_lio_node.hpp"
#include "node_test_support.hpp"

#include <gtest/gtest.h>

#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>

namespace {

using fast_lio::core::CoreLifecycle;
using fast_lio::core::FastLioCore;
using fast_lio::core::StartResult;
using fast_lio::core::StartStatus;
using fast_lio::ros2::FastLioNode;
using fast_lio::ros2::TerminationKind;
using fast_lio::ros2::test::NodeTestRoot;
using fast_lio::ros2::test::makeNodeTestContext;
using fast_lio::ros2::test::makeNodeTestOptions;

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

}  // namespace
