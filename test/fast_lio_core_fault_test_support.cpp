#include "fast_lio_core_fault_test_support.hpp"

#include "fast_lio_core_session_test_support.hpp"

#include <algorithm>
#include <chrono>
#include <thread>
#include <variant>

namespace fast_lio {
namespace core {
namespace test {

// Returns one nine-point plane frame that reaches mapping insertion.
Mid360Frame makeFaultMappingFrame(double timestamp_seconds) {
  Mid360Frame frame;
  frame.timestamp_seconds = timestamp_seconds;
  for (int x = -1; x <= 1; ++x) {
    for (int y = -1; y <= 1; ++y) {
      frame.points.push_back(
          Mid360Point{
              static_cast<float>(x),
              static_cast<float>(y),
              1.0F,
              static_cast<std::uint8_t>((x + 1) * 3 + y + 1),
              0x10,
              0,
              0});
    }
  }
  return frame;
}

// Returns one finite stationary native-unit IMU value.
ImuSample makeFaultImu(double timestamp_seconds) {
  return ImuSample{
      timestamp_seconds,
      {0.0, 0.0, 1.0},
      {0.0, 0.0, 0.0}};
}

// Starts and anchors one fault-test core in session 1.
void startAndAnchorFaultCore(
    FastLioCore& core,
    EventRecorder& events) {
  startSessionCore(core, events);
  anchorSession(core);
}

// Submits one complete zero-duration group at the supplied timestamp.
void submitFaultGroup(
    FastLioCore& core,
    double timestamp_seconds) {
  require(
      core.pushLidar(
          makeFaultMappingFrame(timestamp_seconds)).status ==
              InputStatus::kAccepted &&
          core.pushImu(makeFaultImu(timestamp_seconds)).status ==
              InputStatus::kAccepted,
      "fault-test group input was rejected");
}

// Verifies one terminal event/state and then safely stops the core.
void requireTerminalFault(
    FastLioCore& core,
    EventRecorder& events,
    TerminalFaultReason reason) {
  waitForLifecycle(core, CoreLifecycle::kTerminal);
  const auto deadline =
      std::chrono::steady_clock::now() +
      std::chrono::seconds(5);
  while (true) {
    const std::vector<ControlEvent> observed =
        events.snapshot();
    if (std::any_of(
            observed.begin(),
            observed.end(),
            [](const ControlEvent& event) {
              return std::holds_alternative<TerminalFault>(
                  event);
            })) {
      break;
    }
    require(
        std::chrono::steady_clock::now() < deadline,
        "terminal event callback timed out");
    std::this_thread::yield();
  }
  const CoreState state = core.state();
  const std::vector<ControlEvent> snapshot = events.snapshot();
  const std::size_t terminal_count =
      static_cast<std::size_t>(std::count_if(
          snapshot.begin(),
          snapshot.end(),
          [](const ControlEvent& event) {
            return std::holds_alternative<TerminalFault>(
                event);
          }));
  require(
      (snapshot.size() == 2 || snapshot.size() == 3) &&
          terminal_count == 1 &&
          std::holds_alternative<SessionStarted>(
              snapshot.front()) &&
          std::holds_alternative<TerminalFault>(
              snapshot.back()) &&
          (snapshot.size() == 2 ||
           std::holds_alternative<ImuInitializationCompleted>(
               snapshot[1])),
      "terminal event count or type differs");
  const TerminalFault& fault =
      std::get<TerminalFault>(snapshot.back());
  require(
      fault.session_id == 1 &&
          fault.reason == reason &&
          state.session_id == 1 &&
          state.terminal_fault == reason &&
          state.outputs.attempted_control_events ==
              snapshot.size() &&
          !state.event_delivery_failed,
      "terminal event payload or query state differs");
  require(
      core.pushImu(makeFaultImu(1.0)).status ==
          InputStatus::kTerminal,
      "terminal core accepted later input");
  core.stop();
  require(
      core.state().lifecycle == CoreLifecycle::kStopped,
      "terminal core did not stop safely");
}

}  // namespace test
}  // namespace core
}  // namespace fast_lio
