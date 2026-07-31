#include "fast_lio_core_session_test_support.hpp"
#include "fast_lio_core_test_access.hpp"

#include <exception>
#include <future>
#include <iostream>
#include <variant>
#include <vector>

void verifyFastLioCorePreAnchorSessionMatrix();
void verifyFastLioCoreSessionReplacements();

namespace {

using namespace fast_lio::core;
using namespace fast_lio::core::test;
using namespace fast_lio::core::testing;

// Verifies later input observes Transitioning during candidate construction.
void verifyTransitionExcludesLaterInput() {
  resetCoreTestHooks();
  EventRecorder events;
  FastLioCore core(makeValidCoreConfig());
  startSessionCore(core, events);
  anchorSession(core);
  blockNextLifecyclePoint(
      LifecycleBlockPoint::kSessionReplacementConstruction);
  require(
      core.notifyInputDiscontinuity(
          InputDiscontinuityReason::kExternalInputLoss).status ==
          InputStatus::kAccepted,
      "transition trigger was rejected");
  waitForCoreTestBlock();
  require(
      core.pushImu(makeSessionImu(0.01)).status ==
          InputStatus::kTransitioning,
      "later input entered a session under construction");
  releaseCoreTestBlock();
  events.waitForCount(3);
  core.stop();
}

// Verifies candidate allocation failure preserves the last committed ID.
void verifyTransitionConstructionFailure() {
  resetCoreTestHooks();
  EventRecorder events;
  FastLioCore core(makeValidCoreConfig());
  startSessionCore(core, events);
  anchorSession(core);
  failNextStartupAt(
      StartupFailurePoint::kReplacementSessionConstruction);
  require(
      core.notifyInputDiscontinuity(
          InputDiscontinuityReason::kExternalInputLoss).status ==
          InputStatus::kAccepted,
      "failing replacement trigger was rejected");
  waitForLifecycle(core, CoreLifecycle::kTerminal);
  events.waitForCount(2);
  const std::vector<ControlEvent> snapshot = events.snapshot();
  require(
      core.state().session_id == 1 &&
          snapshot.size() == 2 &&
          std::holds_alternative<TerminalFault>(snapshot[1]) &&
          std::get<TerminalFault>(snapshot[1]).reason ==
              TerminalFaultReason::kInternalInvariant,
      "failed replacement consumed an ID or emitted a session transition");
  core.stop();
}

}  // namespace

// Runs the complete task-3.3 cold-session transition contract.
int main() {
  try {
    verifyFastLioCorePreAnchorSessionMatrix();
    verifyFastLioCoreSessionReplacements();
    verifyTransitionExcludesLaterInput();
    verifyTransitionConstructionFailure();
    std::cout << "FastLioCore session transition contract passed\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "FastLioCore session transition contract failed: "
              << error.what() << '\n';
    return 1;
  }
}
