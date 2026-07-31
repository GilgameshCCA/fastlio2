#include "fast_lio_core_lifecycle_test_support.hpp"
#include "fast_lio_core_test_access.hpp"
#include "result_pool_test_access.hpp"

#include <future>
#include <limits>
#include <memory>
#include <stdexcept>

namespace {

using namespace fast_lio::core;
using namespace fast_lio::core::test;
using namespace fast_lio::core::testing;

// Returns whether constructing a core rejects the supplied configuration.
bool constructionRejects(FastLioCoreConfig config) {
  try {
    FastLioCore core(std::move(config));
  } catch (const std::invalid_argument&) {
    return true;
  }
  return false;
}

// Verifies integrated configuration and pool-size overflow validation.
void verifyConstructionValidation() {
  FastLioCoreConfig config = makeValidCoreConfig();
  config.result_queue_capacity = 0;
  require(constructionRejects(config), "Q=0 was accepted");

  config = makeValidCoreConfig();
  config.result_queue_capacity =
      std::numeric_limits<std::size_t>::max();
  require(constructionRejects(config), "Q+2 overflow was accepted");

  config = makeValidCoreConfig();
  config.outputs = {true, true, true, true, true};
  const std::size_t bytes_per_slot =
      kMaximumMappingSourcePoints *
      sizeof(PointCloudView::Point) * 5;
  config.result_queue_capacity =
      std::numeric_limits<std::size_t>::max() /
          bytes_per_slot +
      1;
  require(
      constructionRejects(config),
      "aggregate point-storage byte overflow was accepted");

  config = makeValidCoreConfig();
  config.frontend.preprocessing.blind =
      std::numeric_limits<double>::quiet_NaN();
  require(
      constructionRejects(config),
      "invalid frontend configuration reached start()");

  config = makeValidCoreConfig();
  config.mapping.scan_voxel_leaf_size = 0.0;
  require(
      constructionRejects(config),
      "invalid mapping configuration reached start()");

  config = makeValidCoreConfig();
  config.frontend.max_points_per_frame =
      kMaximumMappingSourcePoints + 1;
  require(
      constructionRejects(config),
      "frontend capacity above the mapping bound was accepted");
}

// Verifies pool allocation failure rolls back to Created and permits retry.
void verifyPoolFailureRetry() {
  resetCoreTestHooks();
  EventRecorder events;
  FastLioCore core(makeValidCoreConfig());
  registerRequiredCallbacks(
      core,
      [&events](const ControlEvent& event) { events.record(event); });
  failNextStartupAt(StartupFailurePoint::kResultPoolConstruction);

  const StartResult failed = core.start();
  require(
      failed.status == StartStatus::kResourceFailure &&
          failed.lifecycle == CoreLifecycle::kCreated &&
          !failed.session_id.has_value() &&
          !FastLioCoreTestAccess::resultPoolSnapshot(core).has_value() &&
          events.count() == 0,
      "pool startup failure committed resources or events");

  require(
      core.start().status == StartStatus::kSuccess,
      "pool startup failure did not permit Created retry");
  events.waitForCount(1);
  const auto snapshot =
      FastLioCoreTestAccess::resultPoolSnapshot(core);
  require(
      snapshot.has_value() &&
          snapshot->slot_count ==
              makeValidCoreConfig().result_queue_capacity +
                  kResultPoolExtraSlots,
      "successful retry omitted the fixed result pool");
  core.stop();
}

// Verifies stop can cancel startup while pool construction is controlled.
void verifyStopDuringPoolConstruction() {
  resetCoreTestHooks();
  EventRecorder events;
  FastLioCore core(makeValidCoreConfig());
  registerRequiredCallbacks(
      core,
      [&events](const ControlEvent& event) { events.record(event); });
  blockNextLifecyclePoint(
      LifecycleBlockPoint::kResultPoolConstruction);

  auto start = std::async(
      std::launch::async, [&core] { return core.start(); });
  waitForCoreTestBlock();
  auto stop = std::async(
      std::launch::async, [&core] { core.stop(); });
  waitForLifecycle(core, CoreLifecycle::kStopping);
  releaseCoreTestBlock();

  const StartResult canceled = start.get();
  stop.get();
  require(
      canceled.status == StartStatus::kCanceled &&
          core.state().lifecycle == CoreLifecycle::kStopped &&
          !core.state().session_id.has_value() &&
          !FastLioCoreTestAccess::resultPoolSnapshot(core).has_value() &&
          events.count() == 0,
      "stop did not cancel uncommitted pool startup");
}

// Verifies a checked-out lease remains valid past FastLioCore destruction.
void verifyLeaseOutlivesCore() {
  resetCoreTestHooks();
  const std::uint64_t prior_destructions =
      ResultPoolTestAccess::destructionCount();
  FrameResultLease lease;
  {
    auto core =
        std::make_unique<FastLioCore>(makeValidCoreConfig());
    registerRequiredCallbacks(*core, [](const ControlEvent&) {});
    require(
        core->start().status == StartStatus::kSuccess,
        "outliving-core case did not start");
    lease = FastLioCoreTestAccess::acquireResultLease(*core);
    require(
        static_cast<bool>(lease),
        "core result pool did not issue a test lease");
  }
  require(
      lease && lease.get() != nullptr &&
          ResultPoolTestAccess::destructionCount() ==
              prior_destructions,
      "core destruction invalidated its outstanding lease");
  lease = {};
  require(
      ResultPoolTestAccess::destructionCount() ==
          prior_destructions + 1,
      "outstanding core lease did not release its control block");
}

}  // namespace

// Runs construction, rollback, cancellation, and core-lifetime pool checks.
void verifyFastLioCorePoolStartup() {
  verifyConstructionValidation();
  verifyPoolFailureRetry();
  verifyStopDuringPoolConstruction();
  verifyLeaseOutlivesCore();
}

// Runs only the lease-beyond-core-lifetime check for targeted Helgrind.
void verifyFastLioCoreLeaseOutlivesCore() {
  verifyLeaseOutlivesCore();
}
