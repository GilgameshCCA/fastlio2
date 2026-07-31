#include "fast_lio_core_fault_test_support.hpp"
#include "fast_lio_core_test_access.hpp"

#include <chrono>
#include <thread>

namespace {

using namespace fast_lio::core;
using namespace fast_lio::core::test;
using namespace fast_lio::core::testing;

constexpr auto kFaultTimeout = std::chrono::seconds(5);

// Verifies one real MappingEngine preflight fault terminates exactly once.
void verifyMappingPreflightFault() {
  resetCoreTestHooks();
  EventRecorder events;
  FastLioCore core(makeValidCoreConfig());
  startAndAnchorFaultCore(core, events);
  failNextWorkerAt(
      WorkerFailurePoint::kMappingPreflightInvalidInput);
  submitFaultGroup(core, 0.01);
  requireTerminalFault(
      core, events, TerminalFaultReason::kInvalidInput);
}

// Verifies a completed mapping fault wins over a concurrent session request.
void verifyMappingFaultWinsConcurrentDiscontinuity() {
  resetCoreTestHooks();
  EventRecorder events;
  FastLioCore core(makeValidCoreConfig());
  startAndAnchorFaultCore(core, events);
  failNextWorkerAt(
      WorkerFailurePoint::kMappingPreflightInvalidInput);
  blockNextLifecyclePoint(LifecycleBlockPoint::kMapping);
  submitFaultGroup(core, 0.01);
  waitForCoreTestBlock();
  const InputResult discontinuity =
      core.notifyInputDiscontinuity(
          InputDiscontinuityReason::kExternalInputLoss);
  releaseCoreTestBlock();
  require(
      discontinuity.status == InputStatus::kAccepted,
      "concurrent discontinuity was not accepted");
  const auto deadline =
      std::chrono::steady_clock::now() + kFaultTimeout;
  CoreState observed = core.state();
  while (observed.lifecycle == CoreLifecycle::kRunning &&
         observed.session_id == std::uint64_t{1}) {
    require(
        std::chrono::steady_clock::now() < deadline,
        "fault/discontinuity arbitration timed out");
    std::this_thread::yield();
    observed = core.state();
  }
  require(
      observed.lifecycle == CoreLifecycle::kTerminal &&
          observed.session_id == std::uint64_t{1} &&
          observed.terminal_fault ==
              TerminalFaultReason::kInvalidInput,
      "completed mapping fault was lost to a session transition");
  requireTerminalFault(
      core, events, TerminalFaultReason::kInvalidInput);
}

// Verifies a runtime invariant exception maps to the closed terminal reason.
void verifyInternalInvariantFault() {
  resetCoreTestHooks();
  EventRecorder events;
  FastLioCore core(makeValidCoreConfig());
  startAndAnchorFaultCore(core, events);
  failNextWorkerAt(
      WorkerFailurePoint::kInternalInvariant);
  submitFaultGroup(core, 0.01);
  requireTerminalFault(
      core, events, TerminalFaultReason::kInternalInvariant);
}

// Feeds groups serially until the armed real late map-commit fault is reached.
void verifyLateMapCommitFault() {
  resetCoreTestHooks();
  EventRecorder events;
  FastLioCoreConfig config = makeValidCoreConfig();
  config.mapping.scan_voxel_leaf_size = 0.25;
  FastLioCore core(config);
  startAndAnchorFaultCore(core, events);
  failNextWorkerAt(WorkerFailurePoint::kLateMapCommit);

  for (std::size_t index = 1;
       index <= 40 &&
       core.state().lifecycle == CoreLifecycle::kRunning;
       ++index) {
    const std::uint64_t prior_idle_waits =
        workerIdleWaitCount();
    submitFaultGroup(
        core, static_cast<double>(index) * 0.01);
    const auto deadline =
        std::chrono::steady_clock::now() + kFaultTimeout;
    while (core.state().lifecycle == CoreLifecycle::kRunning &&
           workerIdleWaitCount() == prior_idle_waits) {
      require(
          std::chrono::steady_clock::now() < deadline,
          "late map-commit setup mapping timed out");
      std::this_thread::yield();
    }
  }
  requireTerminalFault(
      core, events, TerminalFaultReason::kMapCommit);
}

}  // namespace

// Runs the task-3.4 mapping and invariant terminal-fault paths.
void verifyFastLioCoreMappingFaults() {
  verifyMappingPreflightFault();
  verifyMappingFaultWinsConcurrentDiscontinuity();
  verifyInternalInvariantFault();
  verifyLateMapCommitFault();
}
