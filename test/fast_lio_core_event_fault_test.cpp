#include "fast_lio_core_fault_test_support.hpp"
#include "fast_lio_core_session_test_support.hpp"
#include "fast_lio_core_test_access.hpp"

#include <atomic>
#include <chrono>
#include <future>
#include <stdexcept>
#include <thread>
#include <variant>

namespace {

using namespace fast_lio::core;
using namespace fast_lio::core::test;
using namespace fast_lio::core::testing;

// Registers callbacks whose event callback always throws after counting.
void registerThrowingEventCallback(
    FastLioCore& core,
    std::atomic<std::uint64_t>& calls) {
  require(
      core.setResultCallback([](FrameResultLease&&) {}),
      "throwing test result callback registration failed");
  require(
      core.setEventCallback(
          [&calls](const ControlEvent&) {
            ++calls;
            throw std::runtime_error("event callback fault");
          }),
      "throwing test event callback registration failed");
}

// Verifies the initial callback can fault before start() returns success.
void verifyInitialCallbackFaultBeforeStartReturn() {
  resetCoreTestHooks();
  FastLioCore core(makeValidCoreConfig());
  std::atomic<std::uint64_t> calls{0};
  registerThrowingEventCallback(core, calls);
  blockNextLifecyclePoint(
      LifecycleBlockPoint::kAfterStartupCommitBeforeReturn);
  auto start = std::async(
      std::launch::async, [&core] { return core.start(); });
  waitForCoreTestBlock();
  waitForLifecycle(core, CoreLifecycle::kTerminal);
  require(
      start.wait_for(std::chrono::milliseconds(0)) !=
          std::future_status::ready,
      "start returned before the controlled callback fault");
  releaseCoreTestBlock();
  require(
      start.get().status == StartStatus::kSuccess &&
          calls.load() == 1 &&
          core.state().event_delivery_failed &&
          core.state().terminal_fault ==
              TerminalFaultReason::kEventCallbackException,
      "pre-return event callback fault state differs");
  core.stop();
}

// Verifies the initial callback can fault after start() returns success.
void verifyInitialCallbackFaultAfterStartReturn() {
  resetCoreTestHooks();
  FastLioCore core(makeValidCoreConfig());
  std::atomic<std::uint64_t> calls{0};
  registerThrowingEventCallback(core, calls);
  blockNextLifecyclePoint(
      LifecycleBlockPoint::kBeforeInitialEventBatch);
  require(
      core.start().status == StartStatus::kSuccess,
      "post-return callback test did not start");
  waitForCoreTestBlock();
  require(
      core.state().lifecycle == CoreLifecycle::kRunning,
      "initial callback ran before controlled release");
  releaseCoreTestBlock();
  waitForLifecycle(core, CoreLifecycle::kTerminal);
  require(
      calls.load() == 1 &&
          core.state().event_delivery_failed &&
          core.state().outputs.attempted_control_events == 1,
      "post-return event callback fault state differs");
  core.stop();
}

// Verifies a transition-event throw is not retried or recursively reported.
void verifyTransitionEventCallbackFault() {
  resetCoreTestHooks();
  EventRecorder events;
  FastLioCore core(makeValidCoreConfig());
  require(
      core.setResultCallback([](FrameResultLease&&) {}),
      "transition callback result registration failed");
  require(
      core.setEventCallback(
          [&events](const ControlEvent& event) {
            events.record(event);
            if (std::holds_alternative<SessionInterrupted>(event)) {
              throw std::runtime_error("transition event fault");
            }
          }),
      "transition callback registration failed");
  require(core.start().status == StartStatus::kSuccess, "core did not start");
  events.waitForCount(1);
  anchorSession(core);
  require(
      core.notifyInputDiscontinuity(
          InputDiscontinuityReason::kExternalInputLoss).status ==
          InputStatus::kAccepted,
      "transition callback fault trigger was rejected");
  waitForLifecycle(core, CoreLifecycle::kTerminal);
  events.waitForCount(2);
  const CoreState state = core.state();
  require(
      events.count() == 2 &&
          state.session_id == 2 &&
          state.event_delivery_failed &&
          state.terminal_fault ==
              TerminalFaultReason::kEventCallbackException &&
          state.outputs.attempted_control_events == 2,
      "transition callback was retried or recursively reported");
  core.stop();
}

// Verifies a TerminalFault callback throw preserves the algorithm cause.
void verifyTerminalEventCallbackFault() {
  resetCoreTestHooks();
  EventRecorder events;
  FastLioCore core(makeValidCoreConfig());
  require(
      core.setResultCallback([](FrameResultLease&&) {}),
      "terminal callback result registration failed");
  require(
      core.setEventCallback(
          [&events](const ControlEvent& event) {
            events.record(event);
            if (std::holds_alternative<TerminalFault>(event)) {
              throw std::runtime_error("terminal event fault");
            }
          }),
      "terminal callback registration failed");
  require(core.start().status == StartStatus::kSuccess, "core did not start");
  events.waitForCount(1);
  anchorSession(core);
  failNextWorkerAt(
      WorkerFailurePoint::kMappingPreflightInvalidInput);
  submitFaultGroup(core, 0.01);
  waitForLifecycle(core, CoreLifecycle::kTerminal);
  events.waitForCount(2);
  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (!core.state().event_delivery_failed) {
    require(
        std::chrono::steady_clock::now() < deadline,
        "terminal event callback failure was not latched");
    std::this_thread::yield();
  }
  const CoreState state = core.state();
  require(
      events.count() == 2 &&
          state.event_delivery_failed &&
          state.terminal_fault ==
              TerminalFaultReason::kInvalidInput &&
          state.outputs.attempted_control_events == 2,
      "terminal event fault replaced cause or recursed");
  core.stop();
}

}  // namespace

// Runs controlled event-callback terminal timing and recursion tests.
void verifyFastLioCoreEventFaults() {
  verifyInitialCallbackFaultBeforeStartReturn();
  verifyInitialCallbackFaultAfterStartReturn();
  verifyTransitionEventCallbackFault();
  verifyTerminalEventCallbackFault();
}
