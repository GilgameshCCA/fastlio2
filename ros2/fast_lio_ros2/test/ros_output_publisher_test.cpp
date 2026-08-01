#include "ros_output_publisher_internal.hpp"

#include <gtest/gtest.h>

#include <stdexcept>

namespace {

using fast_lio::ros2::CancellationReason;
using fast_lio::ros2::ShutdownLatch;
using fast_lio::ros2::SinkStatus;
using fast_lio::ros2::detail::publishChecked;

// Verifies a context-valid middleware exception is a partial consumer failure.
TEST(RosOutputPublisherTest, ClassifiesContextValidExceptionAsFailure) {
  ShutdownLatch latch;
  const auto outcome = publishChecked(
      latch,
      [] { return true; },
      [] { throw std::runtime_error("injected publish failure"); });

  EXPECT_EQ(outcome.status, SinkStatus::kFailure);
  EXPECT_TRUE(outcome.incomplete_side_effect_possible);
}

// Verifies pre-call node cancellation skips the middleware invocation.
TEST(RosOutputPublisherTest, SkipsPublishAfterNodeRequest) {
  ShutdownLatch latch;
  latch.requestNodeShutdown();
  bool called = false;
  const auto outcome = publishChecked(
      latch,
      [] { return true; },
      [&called] { called = true; });

  EXPECT_EQ(outcome.status, SinkStatus::kNodeRequestedCancellation);
  EXPECT_FALSE(outcome.incomplete_side_effect_possible);
  EXPECT_FALSE(called);
}

// Verifies a context loss during publish preserves possible side effects.
TEST(RosOutputPublisherTest, ClassifiesPostCallExternalCancellation) {
  ShutdownLatch latch;
  bool context_valid = true;
  const auto outcome = publishChecked(
      latch,
      [&context_valid] { return context_valid; },
      [&context_valid] { context_valid = false; });

  EXPECT_EQ(outcome.status, SinkStatus::kExternalContextCancellation);
  EXPECT_TRUE(outcome.incomplete_side_effect_possible);
}

// Verifies the monotonic node latch wins over simultaneous context loss.
TEST(RosOutputPublisherTest, NodeRequestWinsAfterPublish) {
  ShutdownLatch latch;
  bool context_valid = true;
  const auto outcome = publishChecked(
      latch,
      [&context_valid] { return context_valid; },
      [&latch, &context_valid] {
        context_valid = false;
        latch.requestNodeShutdown();
      });

  EXPECT_EQ(outcome.status, SinkStatus::kNodeRequestedCancellation);
  EXPECT_TRUE(outcome.incomplete_side_effect_possible);
  EXPECT_EQ(
      latch.classify(context_valid),
      CancellationReason::kNodeRequested);
}

}  // namespace
