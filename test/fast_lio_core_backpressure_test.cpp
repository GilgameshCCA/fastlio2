#include "fast_lio_core_result_callback_test_support.hpp"
#include "fast_lio_core_fault_test_support.hpp"
#include "fast_lio_core_test_access.hpp"

#include <chrono>
#include <future>

namespace {

using namespace fast_lio::core;
using namespace fast_lio::core::test;
using namespace fast_lio::core::testing;

// Returns a small core configuration that reaches mapping updates.
FastLioCoreConfig makeOutputConfig(std::size_t queue_capacity) {
  FastLioCoreConfig config = makeValidCoreConfig();
  config.result_queue_capacity = queue_capacity;
  config.mapping.scan_voxel_leaf_size = 0.25;
  return config;
}

// Verifies idle delivery and caller-owned drop-oldest/keep-newest behavior.
void verifyCallerQueueBackpressure() {
  resetCoreTestHooks();
  EventRecorder events;
  BoundedLeaseQueue queue(2);
  FastLioCore core(makeOutputConfig(2));
  startAnchoredOutputCore(
      core,
      events,
      [&queue](FrameResultLease&& lease) {
        queue.push(std::move(lease));
      },
      [&events](const ControlEvent& event) {
        events.record(event);
      });
  require(
      queue.size() == 0 &&
          core.state().outputs.delivered_frame_results == 0,
      "idle core manufactured a result");

  std::size_t group_index = 0;
  driveCoreUntil(
      core,
      group_index,
      [&core] {
        return core.state().outputs.delivered_frame_results >= 5;
      });
  const CoreState state = core.state();
  require(
      queue.size() == 2 &&
          queue.droppedOldestCount() == 3 &&
          state.outputs.delivered_frame_results == 5 &&
          state.outputs.pool_exhausted_frame_results == 0 &&
          state.lifecycle == CoreLifecycle::kRunning,
      "caller queue backpressure leaked into core accounting");
  queue.clear();
  core.stop();
}

// Verifies violating Q+2 only drops current results and estimation continues.
void verifyCorePoolExhaustion() {
  resetCoreTestHooks();
  EventRecorder events;
  BoundedLeaseQueue violating_holder(3);
  FastLioCore core(makeOutputConfig(1));
  startAnchoredOutputCore(
      core,
      events,
      [&violating_holder](FrameResultLease&& lease) {
        violating_holder.push(std::move(lease));
      },
      [&events](const ControlEvent& event) {
        events.record(event);
      });

  std::size_t group_index = 0;
  driveCoreUntil(
      core,
      group_index,
      [&core] {
        return core.state().outputs.delivered_frame_results >= 3;
      });
  require(
      violating_holder.size() == 3,
      "violating caller did not retain Q+2 leases");
  driveCoreUntil(
      core,
      group_index,
      [&core] {
        return core.state()
                   .outputs.pool_exhausted_frame_results >= 1;
      });
  require(
      core.state().lifecycle == CoreLifecycle::kRunning &&
          core.state().outputs.delivered_frame_results == 3,
      "pool exhaustion stopped estimation or invoked the callback");

  violating_holder.releaseOldest();
  driveCoreUntil(
      core,
      group_index,
      [&core] {
        return core.state().outputs.delivered_frame_results >= 4;
      });
  require(
      core.state().outputs.pool_exhausted_frame_results == 1 &&
          core.state().lifecycle == CoreLifecycle::kRunning,
      "released pool slot did not restore later delivery");
  violating_holder.clear();
  core.stop();
}

// Verifies stop waits for a committed slow callback and cancels later work.
void verifySlowResultCallbackStop() {
  resetCoreTestHooks();
  EventRecorder events;
  ResultCallbackGate gate;
  FastLioCore core(makeOutputConfig(1));
  startAnchoredOutputCore(
      core,
      events,
      [&gate](FrameResultLease&& lease) {
        gate.invoke(std::move(lease));
      },
      [&events](const ControlEvent& event) {
        events.record(event);
      });

  std::size_t group_index = 0;
  driveCoreUntil(
      core,
      group_index,
      [&gate] { return gate.entryCount() == 1; });
  require(
      core.pushImu(makeFaultImu(2.0)).status ==
          InputStatus::kAccepted,
      "slow-callback input was not accepted quickly");

  auto stop = std::async(
      std::launch::async, [&core] { core.stop(); });
  waitForLifecycle(core, CoreLifecycle::kStopping);
  require(
      stop.wait_for(std::chrono::milliseconds(0)) !=
          std::future_status::ready,
      "stop returned while a result callback was active");
  gate.release();
  stop.get();
  require(
      gate.entryCount() == 1 &&
          core.state().lifecycle == CoreLifecycle::kStopped,
      "stop started another result callback after linearization");
}

}  // namespace

// Runs caller queue, pool exhaustion, and slow callback backpressure checks.
void verifyFastLioCoreBackpressure() {
  verifyCallerQueueBackpressure();
  verifyCorePoolExhaustion();
  verifySlowResultCallbackStop();
}
