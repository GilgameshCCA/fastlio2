#include "fast_lio_core_lifecycle_test_support.hpp"

#include <atomic>
#include <variant>

namespace {

using namespace fast_lio::core;
using namespace fast_lio::core::test;

// Verifies callback prerequisites and Created/Stopped input dispositions.
void verifyCreatedContracts() {
  FastLioCore missing_callbacks(makeValidCoreConfig());
  require(
      missing_callbacks.state().lifecycle == CoreLifecycle::kCreated &&
          !missing_callbacks.state().session_id.has_value(),
      "new core is not Created without a session");
  require(
      missing_callbacks.pushImu({}).status == InputStatus::kNotRunning,
      "Created IMU input did not report not-running");
  require(
      missing_callbacks.pushLidar({}).status == InputStatus::kNotRunning,
      "Created LiDAR input did not report not-running");
  require(
      missing_callbacks.notifyInputDiscontinuity(
          InputDiscontinuityReason::kExternalInputLoss).status ==
          InputStatus::kNotRunning,
      "Created discontinuity did not report not-running");
  require(
      missing_callbacks.start().status == StartStatus::kRejected,
      "start accepted missing callbacks");
  require(
      !missing_callbacks.setResultCallback({}) &&
          !missing_callbacks.setEventCallback({}),
      "empty callback registration was accepted");

  FastLioCore one_callback(makeValidCoreConfig());
  require(
      one_callback.setResultCallback([](FrameResultLease&&) {}),
      "result callback was rejected while Created");
  require(
      one_callback.start().status == StartStatus::kRejected,
      "start accepted a missing event callback");

  missing_callbacks.stop();
  require(
      missing_callbacks.state().lifecycle == CoreLifecycle::kStopped,
      "Created stop did not commit Stopped");
  missing_callbacks.stop();
  require(
      missing_callbacks.start().status == StartStatus::kRejected,
      "Stopped core restarted");
}

// Verifies one successful start, ordered first event, and permanent stop.
void verifySuccessfulLifecycle() {
  EventRecorder events;
  FastLioCore core(makeValidCoreConfig());
  registerRequiredCallbacks(
      core,
      [&events](const ControlEvent& event) { events.record(event); });

  const StartResult started = core.start();
  require(
      started.status == StartStatus::kSuccess &&
          started.lifecycle == CoreLifecycle::kRunning &&
          started.session_id == std::optional<std::uint64_t>{1},
      "successful start result differs");
  require(
      core.start().status == StartStatus::kRejected,
      "Running core accepted a second start");
  require(
      !core.setResultCallback([](FrameResultLease&&) {}) &&
          !core.setEventCallback([](const ControlEvent&) {}),
      "Running core replaced a callback");

  events.waitForCount(1);
  require(
      events.count() == 1 && events.firstIsSessionStarted(1),
      "initial SessionStarted event differs");
  const CoreState running = core.state();
  require(
      running.lifecycle == CoreLifecycle::kRunning &&
          running.session_id == std::optional<std::uint64_t>{1} &&
          running.outputs.attempted_control_events == 1,
      "Running state snapshot differs");

  core.stop();
  require(
      core.state().lifecycle == CoreLifecycle::kStopped,
      "Running stop did not commit Stopped");
  require(
      core.pushImu({}).status == InputStatus::kStopped,
      "Stopped input disposition differs");
  core.stop();
}

// Verifies a throwing initial event callback enters Terminal without escaping.
void verifyTerminalStop() {
  std::atomic<bool> callback_entered{false};
  FastLioCore core(makeValidCoreConfig());
  registerRequiredCallbacks(
      core,
      [&callback_entered](const ControlEvent&) {
        callback_entered.store(true);
        throw 1;
      });

  require(
      core.start().status == StartStatus::kSuccess,
      "event-failure start did not commit");
  waitForLifecycle(core, CoreLifecycle::kTerminal);
  const CoreState terminal = core.state();
  require(
      callback_entered.load() &&
          terminal.event_delivery_failed &&
          terminal.terminal_fault ==
              TerminalFaultReason::kEventCallbackException &&
          terminal.outputs.attempted_control_events == 1,
      "event callback failure state differs");
  require(
      core.pushImu({}).status == InputStatus::kTerminal,
      "Terminal input disposition differs");
  core.stop();
  require(
      core.state().lifecycle == CoreLifecycle::kStopped,
      "Terminal stop did not commit Stopped");
}

}  // namespace

// Verifies public lifecycle values that do not require injected failures.
void verifyFastLioCoreBasicLifecycle() {
  verifyCreatedContracts();
  verifySuccessfulLifecycle();
  verifyTerminalStop();
}
