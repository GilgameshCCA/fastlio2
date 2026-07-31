#include "fast_lio_core_lifecycle_test_support.hpp"
#include "fast_lio_core_test_access.hpp"

#include <array>
#include <condition_variable>
#include <mutex>
#include <thread>

namespace {

using namespace fast_lio::core;
using namespace fast_lio::core::test;
using namespace fast_lio::core::testing;

/**
 * Reusable two-caller barrier for deterministic concurrent start attempts.
 */
class StartBarrier {
 public:
  // Waits until both callers have arrived, then releases both together.
  void arriveAndWait() {
    std::unique_lock<std::mutex> lock(mutex_);
    ++arrived_;
    condition_.notify_all();
    condition_.wait(lock, [this] { return arrived_ == 2; });
  }

 private:
  std::mutex mutex_;
  std::condition_variable condition_;
  int arrived_ = 0;
};

// Verifies exactly one of two concurrent start calls commits.
void verifyConcurrentStart() {
  resetCoreTestHooks();
  EventRecorder events;
  FastLioCore core(makeValidCoreConfig());
  registerRequiredCallbacks(
      core,
      [&events](const ControlEvent& event) { events.record(event); });

  StartBarrier barrier;
  std::array<StartResult, 2> results;
  std::thread first([&] {
    barrier.arriveAndWait();
    results[0] = core.start();
  });
  std::thread second([&] {
    barrier.arriveAndWait();
    results[1] = core.start();
  });
  first.join();
  second.join();

  const int success_count =
      (results[0].status == StartStatus::kSuccess ? 1 : 0) +
      (results[1].status == StartStatus::kSuccess ? 1 : 0);
  const int rejected_count =
      (results[0].status == StartStatus::kRejected ? 1 : 0) +
      (results[1].status == StartStatus::kRejected ? 1 : 0);
  require(
      success_count == 1 && rejected_count == 1,
      "concurrent starts did not produce one winner");
  events.waitForCount(1);
  core.stop();
}

// Verifies one injected startup resource failure leaves Created and can retry.
void verifyRetryAfterFailure(StartupFailurePoint failure_point) {
  resetCoreTestHooks();
  EventRecorder events;
  FastLioCore core(makeValidCoreConfig());
  registerRequiredCallbacks(
      core,
      [&events](const ControlEvent& event) { events.record(event); });

  failNextStartupAt(failure_point);
  const StartResult failed = core.start();
  require(
      failed.status == StartStatus::kResourceFailure &&
          failed.lifecycle == CoreLifecycle::kCreated &&
          !failed.session_id.has_value(),
      "startup resource failure result differs");
  require(
      core.state().lifecycle == CoreLifecycle::kCreated &&
          !core.state().session_id.has_value() &&
          events.count() == 0,
      "startup resource failure committed state or events");

  require(
      core.start().status == StartStatus::kSuccess,
      "Created retry after resource failure did not start");
  events.waitForCount(1);
  require(
      events.count() == 1 && events.firstIsSessionStarted(1),
      "retry did not commit exactly session 1");
  core.stop();
}

}  // namespace

// Verifies concurrent start arbitration and both startup failure boundaries.
void verifyFastLioCoreStartupTransactions() {
  verifyConcurrentStart();
  verifyRetryAfterFailure(StartupFailurePoint::kSessionConstruction);
  verifyRetryAfterFailure(StartupFailurePoint::kThreadCreation);
}
