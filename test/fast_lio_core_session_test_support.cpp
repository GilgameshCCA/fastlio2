#include "fast_lio_core_session_test_support.hpp"

#include "fast_lio_core_test_access.hpp"

#include <chrono>
#include <thread>
#include <variant>

namespace fast_lio {
namespace core {
namespace test {
namespace {

constexpr auto kSessionTimeout = std::chrono::seconds(5);

}  // namespace

// Returns one finite frame that preprocesses to one zero-duration point.
Mid360Frame makeSessionFrame(double timestamp_seconds) {
  return Mid360Frame{
      timestamp_seconds,
      {{1.0F, 0.0F, 0.0F, 1, 0x10, 0, 0}}};
}

// Returns one finite native-unit IMU sample.
ImuSample makeSessionImu(double timestamp_seconds) {
  return ImuSample{
      timestamp_seconds,
      {0.0, 0.0, 1.0},
      {0.0, 0.0, 0.0}};
}

// Starts one core and waits for SessionStarted(1).
void startSessionCore(FastLioCore& core, EventRecorder& events) {
  registerRequiredCallbacks(
      core,
      [&events](const ControlEvent& event) {
        events.record(event);
      });
  require(
      core.start().status == StartStatus::kSuccess,
      "session-test core did not start");
  events.waitForCount(1);
}

// Submits and waits for the first ready group to commit the time anchor.
void anchorSession(FastLioCore& core) {
  const std::uint64_t prior_anchors =
      testing::coreWorkerTestSnapshot().anchored_groups;
  require(
      core.pushLidar(makeSessionFrame(0.0)).status ==
              InputStatus::kAccepted &&
          core.pushImu(makeSessionImu(0.0)).status ==
              InputStatus::kAccepted,
      "session anchor input was rejected");
  const auto deadline =
      std::chrono::steady_clock::now() + kSessionTimeout;
  while (testing::coreWorkerTestSnapshot().anchored_groups ==
         prior_anchors) {
    require(
        std::chrono::steady_clock::now() < deadline,
        "session anchor timed out");
    std::this_thread::yield();
  }
}

// Verifies the exact old/new transition event order and reason.
void requireSessionTransition(
    const EventRecorder& events,
    std::uint64_t old_session_id,
    std::uint64_t new_session_id,
    SessionInterruptionReason reason) {
  const std::vector<ControlEvent> snapshot = events.snapshot();
  require(snapshot.size() == 3, "session event count differs");
  require(
      std::holds_alternative<SessionStarted>(snapshot[0]) &&
          std::get<SessionStarted>(snapshot[0]).session_id ==
              old_session_id,
      "initial session event differs");
  require(
      std::holds_alternative<SessionInterrupted>(snapshot[1]),
      "second event is not SessionInterrupted");
  const SessionInterrupted& interrupted =
      std::get<SessionInterrupted>(snapshot[1]);
  require(
      interrupted.old_session_id == old_session_id &&
          interrupted.new_session_id == new_session_id &&
          interrupted.reason == reason,
      "session interruption payload differs");
  require(
      std::holds_alternative<SessionStarted>(snapshot[2]) &&
          std::get<SessionStarted>(snapshot[2]).session_id ==
              new_session_id,
      "new SessionStarted event differs");
}

// Waits until the public session identifier equals the requested value.
void waitForSessionId(
    const FastLioCore& core,
    std::uint64_t session_id) {
  const auto deadline =
      std::chrono::steady_clock::now() + kSessionTimeout;
  while (core.state().session_id != session_id) {
    require(
        std::chrono::steady_clock::now() < deadline,
        "session replacement timed out");
    std::this_thread::yield();
  }
}

}  // namespace test
}  // namespace core
}  // namespace fast_lio
