#include "fast_lio_core_fault_test_support.hpp"
#include "fast_lio_core_session_test_support.hpp"
#include "fast_lio_core_test_access.hpp"

#include <array>
#include <chrono>
#include <thread>

namespace {

using namespace fast_lio::core;
using namespace fast_lio::core::test;
using namespace fast_lio::core::testing;

constexpr auto kMaterializationTimeout = std::chrono::seconds(5);

// Waits until one submitted group settles or creates a normal result.
void waitForGroupSettlement(
    const FastLioCore& core,
    std::uint64_t prior_idle_waits) {
  const auto deadline =
      std::chrono::steady_clock::now() + kMaterializationTimeout;
  while (core.state().lifecycle == CoreLifecycle::kRunning) {
    const auto pool =
        FastLioCoreTestAccess::resultPoolSnapshot(core);
    if ((pool.has_value() &&
         pool->materialized_result_count > 0) ||
        workerIdleWaitCount() > prior_idle_waits) {
      return;
    }
    require(
        std::chrono::steady_clock::now() < deadline,
        "core result materialization timed out");
    std::this_thread::yield();
  }
}

// Verifies the worker borrows one slot and uses both direct full-cloud paths.
void verifyWorkerResultMaterialization() {
  resetCoreTestHooks();
  EventRecorder events;
  FastLioCoreConfig config = makeValidCoreConfig();
  config.result_queue_capacity = 1;
  config.mapping.scan_voxel_leaf_size = 0.25;
  config.outputs = {true, true, true, true, true};
  FastLioCore core(config);
  startSessionCore(core, events);
  waitForWorkerIdle();
  std::uint64_t prior_idle_waits = workerIdleWaitCount();
  anchorSession(core);
  while (workerIdleWaitCount() == prior_idle_waits) {
    std::this_thread::yield();
  }

  for (std::size_t index = 1; index <= 40; ++index) {
    const auto snapshot =
        FastLioCoreTestAccess::resultPoolSnapshot(core);
    require(snapshot.has_value(), "started core omitted result pool");
    if (snapshot->materialized_result_count > 0) {
      break;
    }
    prior_idle_waits = workerIdleWaitCount();
    submitFaultGroup(
        core, static_cast<double>(index) * 0.01);
    waitForGroupSettlement(core, prior_idle_waits);
  }

  const auto snapshot =
      FastLioCoreTestAccess::resultPoolSnapshot(core);
  require(
      snapshot.has_value() &&
          snapshot->materialized_result_count == 1 &&
          snapshot->materialized_product_count ==
              std::array<std::uint64_t, 5>{1, 1, 1, 1, 1} &&
          snapshot->direct_product_count ==
              std::array<std::uint64_t, 5>{0, 0, 1, 0, 1} &&
          snapshot->copied_product_count ==
              std::array<std::uint64_t, 5>{1, 1, 0, 1, 0},
      "worker did not use the selected direct/copy materialization paths");
  core.stop();
}

}  // namespace

// Runs the task-4.2 worker-to-result-pool integration check.
void verifyFastLioCoreResultMaterialization() {
  verifyWorkerResultMaterialization();
}
