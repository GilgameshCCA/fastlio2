#include "fast_lio_core_result_callback_test_support.hpp"
#include "fast_lio_core_fault_test_support.hpp"
#include "fast_lio_core_test_access.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <stdexcept>
#include <thread>
#include <variant>

namespace {

using namespace fast_lio::core;
using namespace fast_lio::core::test;
using namespace fast_lio::core::testing;

// Runs one throwing result callback with optional terminal-event failure.
void verifyResultCallbackFault(bool throw_terminal_event) {
  resetCoreTestHooks();
  EventRecorder events;
  std::atomic<std::uint64_t> result_calls{0};
  FastLioCoreConfig config = makeValidCoreConfig();
  config.result_queue_capacity = 1;
  config.mapping.scan_voxel_leaf_size = 0.25;
  FastLioCore core(config);
  startAnchoredOutputCore(
      core,
      events,
      [&result_calls](FrameResultLease&&) {
        ++result_calls;
        throw std::runtime_error("result callback fault");
      },
      [&events, throw_terminal_event](
          const ControlEvent& event) {
        events.record(event);
        if (throw_terminal_event &&
            std::holds_alternative<TerminalFault>(event)) {
          throw std::runtime_error("terminal event fault");
        }
      });

  std::size_t group_index = 0;
  driveCoreUntil(
      core,
      group_index,
      [&core] {
        return core.state().lifecycle ==
            CoreLifecycle::kTerminal;
      });
  const auto terminal_deadline =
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
        std::chrono::steady_clock::now() <
            terminal_deadline,
        "result-callback terminal event was not delivered");
    std::this_thread::yield();
  }
  if (throw_terminal_event) {
    const auto deadline =
        std::chrono::steady_clock::now() +
        std::chrono::seconds(5);
    while (!core.state().event_delivery_failed) {
      require(
          std::chrono::steady_clock::now() < deadline,
          "terminal event callback failure was not latched");
      std::this_thread::yield();
    }
  }

  const CoreState state = core.state();
  const std::vector<ControlEvent> snapshot =
      events.snapshot();
  require(
      result_calls.load() == 1 &&
          snapshot.size() == 3 &&
          std::holds_alternative<
              ImuInitializationCompleted>(snapshot[1]) &&
          std::holds_alternative<TerminalFault>(snapshot[2]) &&
          std::get<TerminalFault>(snapshot[2]).reason ==
              TerminalFaultReason::kResultCallbackException &&
          state.terminal_fault ==
              TerminalFaultReason::kResultCallbackException &&
          state.outputs.delivered_frame_results == 0 &&
          state.outputs.attempted_control_events == 3 &&
          state.event_delivery_failed == throw_terminal_event,
      "result callback fault was retried or changed terminal cause");
  require(
      core.pushImu(makeFaultImu(3.0)).status ==
          InputStatus::kTerminal,
      "result callback fault accepted later input");
  core.stop();
}

}  // namespace

// Verifies result callback faults with successful and failing terminal events.
void verifyFastLioCoreResultCallbackFaults() {
  verifyResultCallbackFault(false);
  verifyResultCallbackFault(true);
}
