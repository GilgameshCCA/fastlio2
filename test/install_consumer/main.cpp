#include "consumer_support.hpp"

#include <array>
#include <atomic>
#include <condition_variable>
#include <exception>
#include <iostream>
#include <mutex>
#include <thread>

namespace {

using namespace fast_lio::core;
using namespace fast_lio::install_test;

// Returns whether one installed map-memory snapshot obeys its fixed bounds.
bool mapMemoryWithinBounds(const MapMemoryStatistics& memory) {
  return memory.live_nodes_limit > 0U &&
      memory.rebuild_log_operations_limit > 0U &&
      memory.live_nodes ==
          memory.published_nodes +
              memory.rebuild_candidate_nodes +
              memory.detached_old_pending_delete_nodes &&
      memory.live_nodes <= memory.live_nodes_high_water &&
      memory.live_nodes_high_water <= memory.live_nodes_limit &&
      memory.rebuild_log_operations <=
          memory.rebuild_log_operations_high_water &&
      memory.rebuild_log_operations_high_water <=
          memory.rebuild_log_operations_limit;
}

/**
 * Two-party barrier used only to launch public start() calls together.
 */
class StartBarrier {
 public:
  // Waits until both start callers arrive.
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

// Registers callbacks that retain results and count control events.
void registerConsumerCallbacks(
    FastLioCore& core,
    BoundedResultQueue& queue,
    EventCounter& events) {
  requireConsumer(
      core.setResultCallback(
          [&queue](FrameResultLease&& lease) {
            queue.push(std::move(lease));
          }) &&
          core.setEventCallback(
              [&events](const ControlEvent& event) {
                events.record(event);
              }),
      "installed callbacks were not registered");
}

// Verifies two independent installed cores run and deliver bounded results.
void verifyIndependentInstances() {
  BoundedResultQueue first_queue(2);
  BoundedResultQueue second_queue(2);
  EventCounter first_events;
  EventCounter second_events;
  FastLioCore first(makeConsumerConfig(2));
  FastLioCore second(makeConsumerConfig(2));
  registerConsumerCallbacks(first, first_queue, first_events);
  registerConsumerCallbacks(second, second_queue, second_events);

  requireConsumer(
      first.start().status == StartStatus::kSuccess &&
          second.start().status == StartStatus::kSuccess,
      "installed independent cores did not start");
  first_events.waitForSessionStarted();
  second_events.waitForSessionStarted();
  feedConsumerCore(first);
  feedConsumerCore(second);
  first_queue.waitForCallbacks(3);
  second_queue.waitForCallbacks(3);

  const CoreState first_running = first.state();
  const CoreState second_running = second.state();
  requireConsumer(
      mapMemoryWithinBounds(first_running.map_memory) &&
          mapMemoryWithinBounds(second_running.map_memory),
      "installed map-memory statistics exceeded their bounds");

  first.stop();
  second.stop();
  requireConsumer(
      first.state().lifecycle == CoreLifecycle::kStopped &&
          second.state().lifecycle == CoreLifecycle::kStopped &&
          first.state().outputs.delivered_frame_results >= 3 &&
          second.state().outputs.delivered_frame_results >= 3 &&
          first.state().outputs.pool_exhausted_frame_results == 0 &&
          second.state().outputs.pool_exhausted_frame_results == 0 &&
          first.state().map_memory.live_nodes_limit == 0U &&
          second.state().map_memory.live_nodes_limit == 0U &&
          first_queue.size() == 2 &&
          second_queue.size() == 2 &&
          first_queue.droppedOldestCount() + first_queue.size() ==
              first_queue.callbackCount() &&
          second_queue.droppedOldestCount() + second_queue.size() ==
              second_queue.callbackCount() &&
          first_events.initializationCompletedCount() == 1 &&
          second_events.initializationCompletedCount() == 1,
      "installed multi-instance or bounded-queue state differs");
}

// Verifies exactly one of two concurrent public start calls succeeds.
void verifyConcurrentStart() {
  BoundedResultQueue queue(1);
  EventCounter events;
  FastLioCore core(makeConsumerConfig(1));
  registerConsumerCallbacks(core, queue, events);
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

  const int successes =
      (results[0].status == StartStatus::kSuccess ? 1 : 0) +
      (results[1].status == StartStatus::kSuccess ? 1 : 0);
  const int rejections =
      (results[0].status == StartStatus::kRejected ? 1 : 0) +
      (results[1].status == StartStatus::kRejected ? 1 : 0);
  requireConsumer(
      successes == 1 && rejections == 1,
      "installed concurrent starts did not select one winner");
  events.waitForSessionStarted();
  core.stop();
  requireConsumer(
      core.start().status == StartStatus::kRejected,
      "installed concurrent-start object restarted after stop");
}

// Verifies a precommit rejection remains Created and can then start once.
void verifyPrecommitRetryAndStableStates() {
  BoundedResultQueue queue(1);
  EventCounter events;
  FastLioCore core(makeConsumerConfig(1));
  requireConsumer(
      core.state().lifecycle == CoreLifecycle::kCreated &&
          core.state().map_memory.live_nodes_limit == 0U &&
          core.pushImu(makeConsumerImu(0.0)).status ==
              InputStatus::kNotRunning &&
          core.setResultCallback(
              [&queue](FrameResultLease&& lease) {
                queue.push(std::move(lease));
              }) &&
          core.start().status == StartStatus::kRejected &&
          core.state().lifecycle == CoreLifecycle::kCreated,
      "installed precommit rejection changed Created state");
  requireConsumer(
      core.setEventCallback(
          [&events](const ControlEvent& event) {
            events.record(event);
          }) &&
          core.start().status == StartStatus::kSuccess,
      "installed precommit retry did not start");
  events.waitForSessionStarted();
  requireConsumer(
      core.state().lifecycle == CoreLifecycle::kRunning &&
          core.start().status == StartStatus::kRejected,
      "installed Running transition matrix differs");
  core.stop();
  core.stop();
  requireConsumer(
      core.state().lifecycle == CoreLifecycle::kStopped &&
          core.pushImu(makeConsumerImu(0.0)).status ==
              InputStatus::kStopped &&
          core.start().status == StartStatus::kRejected,
      "installed Stopped transition matrix differs");
}

// Verifies an installed callback exception exposes Terminal then stops.
void verifyTerminalState() {
  FastLioCore core(makeConsumerConfig(1));
  requireConsumer(
      core.setResultCallback([](FrameResultLease&&) {}) &&
          core.setEventCallback(
              [](const ControlEvent&) {
                throw 1;
              }) &&
          core.start().status == StartStatus::kSuccess,
      "installed terminal-state object did not start");
  waitForConsumerLifecycle(core, CoreLifecycle::kTerminal);
  requireConsumer(
      core.state().terminal_fault ==
              TerminalFaultReason::kEventCallbackException &&
          core.state().event_delivery_failed &&
          core.pushImu(makeConsumerImu(0.0)).status ==
              InputStatus::kTerminal,
      "installed Terminal transition matrix differs");
  core.stop();
  requireConsumer(
      core.state().lifecycle == CoreLifecycle::kStopped,
      "installed Terminal object did not stop");
}

}  // namespace

// Runs the source-tree-external installed runtime contract.
int main() {
  try {
    verifyIndependentInstances();
    verifyConcurrentStart();
    verifyPrecommitRetryAndStableStates();
    verifyTerminalState();
    std::cout
        << "installed FastLioCore runtime contract passed\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr
        << "installed FastLioCore runtime contract failed: "
        << error.what() << '\n';
    return 1;
  }
}
