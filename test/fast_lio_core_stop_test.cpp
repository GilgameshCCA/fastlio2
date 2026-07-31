#include "fast_lio_core_lifecycle_test_support.hpp"
#include "fast_lio_core_test_access.hpp"

#include <atomic>
#include <future>
#include <memory>
#include <thread>

namespace {

using namespace fast_lio::core;
using namespace fast_lio::core::test;
using namespace fast_lio::core::testing;

// Verifies stop cancels an uncommitted candidate startup without a session.
void verifyStopDuringStarting() {
  resetCoreTestHooks();
  FastLioCore core(makeValidCoreConfig());
  registerRequiredCallbacks(core, [](const ControlEvent&) {});
  blockNextLifecyclePoint(LifecycleBlockPoint::kSessionConstruction);

  auto start_future = std::async(
      std::launch::async,
      [&core] { return core.start(); });
  waitForCoreTestBlock();
  require(
      core.state().lifecycle == CoreLifecycle::kStarting,
      "candidate construction did not expose Starting");
  require(
      core.pushImu({}).status == InputStatus::kTransitioning,
      "Starting input did not report transitioning");

  auto stop_future = std::async(
      std::launch::async,
      [&core] { core.stop(); });
  waitForLifecycle(core, CoreLifecycle::kStopping);
  releaseCoreTestBlock();

  const StartResult canceled = start_future.get();
  stop_future.get();
  require(
      canceled.status == StartStatus::kCanceled &&
          canceled.lifecycle == CoreLifecycle::kStopped &&
          !canceled.session_id.has_value() &&
          core.state().lifecycle == CoreLifecycle::kStopped &&
          !core.state().session_id.has_value(),
      "Starting stop did not cancel without committing a session");
}

// Verifies a committed initial event batch may finish after stop linearizes.
void verifyStopBeforeInitialEventBatch() {
  resetCoreTestHooks();
  EventRecorder events;
  FastLioCore core(makeValidCoreConfig());
  registerRequiredCallbacks(
      core,
      [&events](const ControlEvent& event) { events.record(event); });
  blockNextLifecyclePoint(LifecycleBlockPoint::kBeforeInitialEventBatch);

  require(
      core.start().status == StartStatus::kSuccess,
      "event-batch crossing did not start");
  waitForCoreTestBlock();
  auto stop_future = std::async(
      std::launch::async,
      [&core] { core.stop(); });
  waitForLifecycle(core, CoreLifecycle::kStopping);
  releaseCoreTestBlock();
  stop_future.get();

  require(
      events.count() == 1 && events.firstIsSessionStarted(1) &&
          core.state().lifecycle == CoreLifecycle::kStopped,
      "committed event batch did not finish before stop returned");
}

// Verifies stop waits for one callback that was already entered.
void verifyStopDuringCallback() {
  resetCoreTestHooks();
  CallbackGate gate;
  FastLioCore core(makeValidCoreConfig());
  registerRequiredCallbacks(
      core,
      [&gate](const ControlEvent& event) { gate.invoke(event); });
  require(
      core.start().status == StartStatus::kSuccess,
      "callback crossing did not start");
  gate.waitUntilEntered();

  std::atomic<bool> stopped{false};
  std::thread stop_thread([&] {
    core.stop();
    stopped.store(true);
  });
  waitForLifecycle(core, CoreLifecycle::kStopping);
  require(!stopped.load(), "stop returned while callback was active");
  gate.release();
  stop_thread.join();
  require(
      stopped.load() && gate.entryCount() == 1 &&
          core.state().lifecycle == CoreLifecycle::kStopped,
      "stop did not join the active callback");
}

// Verifies two concurrent stop calls share one join and both return Stopped.
void verifyConcurrentStops() {
  resetCoreTestHooks();
  CallbackGate gate;
  FastLioCore core(makeValidCoreConfig());
  registerRequiredCallbacks(
      core,
      [&gate](const ControlEvent& event) { gate.invoke(event); });
  require(
      core.start().status == StartStatus::kSuccess,
      "concurrent-stop case did not start");
  gate.waitUntilEntered();

  std::thread first([&] { core.stop(); });
  std::thread second([&] { core.stop(); });
  waitForLifecycle(core, CoreLifecycle::kStopping);
  gate.release();
  first.join();
  second.join();
  require(
      core.state().lifecycle == CoreLifecycle::kStopped,
      "concurrent stops did not share one terminal state");
}

// Verifies state queries do not wake a worker parked on its condition.
void verifyIdleConditionWait() {
  resetCoreTestHooks();
  EventRecorder events;
  FastLioCore core(makeValidCoreConfig());
  registerRequiredCallbacks(
      core,
      [&events](const ControlEvent& event) { events.record(event); });
  require(
      core.start().status == StartStatus::kSuccess,
      "idle-wait case did not start");
  events.waitForCount(1);
  waitForWorkerIdle();
  const std::uint64_t wait_count = workerIdleWaitCount();
  for (int index = 0; index < 1000; ++index) {
    require(
        core.state().lifecycle == CoreLifecycle::kRunning,
        "state query changed idle lifecycle");
  }
  require(
      workerIdleWaitCount() == wait_count,
      "idle worker polled or state query woke it");
  core.stop();
}

// Verifies destruction uses the same stop path and waits for active callback.
void verifyDestructorJoins() {
  resetCoreTestHooks();
  CallbackGate gate;
  auto core = std::make_unique<FastLioCore>(makeValidCoreConfig());
  registerRequiredCallbacks(
      *core,
      [&gate](const ControlEvent& event) { gate.invoke(event); });
  require(
      core->start().status == StartStatus::kSuccess,
      "destructor crossing did not start");
  gate.waitUntilEntered();

  std::atomic<bool> destroyed{false};
  std::thread destroy_thread([&] {
    core.reset();
    destroyed.store(true);
  });
  require(!destroyed.load(), "destructor returned before callback release");
  gate.release();
  destroy_thread.join();
  require(destroyed.load(), "destructor did not join worker");
}

}  // namespace

// Verifies existing startup/event/callback/idle stop crossing points.
void verifyFastLioCoreStopCrossings() {
  verifyStopDuringStarting();
  verifyStopBeforeInitialEventBatch();
  verifyStopDuringCallback();
  verifyConcurrentStops();
  verifyIdleConditionWait();
  verifyDestructorJoins();
}
