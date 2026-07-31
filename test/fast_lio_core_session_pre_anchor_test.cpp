#include "fast_lio_core_session_test_support.hpp"
#include "fast_lio_core_test_access.hpp"

#include <chrono>
#include <limits>
#include <thread>

namespace {

using namespace fast_lio::core;
using namespace fast_lio::core::test;
using namespace fast_lio::core::testing;

constexpr auto kPreAnchorTimeout = std::chrono::seconds(5);

// Waits for one same-ID cold-session rebuild to commit.
void waitForSameIdRebuild() {
  const auto deadline =
      std::chrono::steady_clock::now() + kPreAnchorTimeout;
  while (coreWorkerTestSnapshot().same_id_session_rebuilds == 0) {
    require(
        std::chrono::steady_clock::now() < deadline,
        "pre-anchor cold-session rebuild timed out");
    std::this_thread::yield();
  }
}

// Verifies input validity rejection before the anchor changes no session.
void verifyPreAnchorInputRejection() {
  resetCoreTestHooks();
  EventRecorder events;
  FastLioCore core(makeValidCoreConfig());
  startSessionCore(core, events);
  ImuSample invalid = makeSessionImu(0.0);
  invalid.specific_force_g[0] =
      std::numeric_limits<double>::quiet_NaN();
  require(
      core.pushImu(invalid).status == InputStatus::kRejected,
      "pre-anchor invalid input was not rejected");
  require(
      core.state().session_id == 1 && events.count() == 1,
      "pre-anchor rejection changed the session");
  core.stop();
}

// Verifies legal epoch changes before the anchor retain session ID 1.
void verifyPreAnchorEpochChanges() {
  {
    resetCoreTestHooks();
    EventRecorder events;
    FastLioCore core(makeValidCoreConfig());
    startSessionCore(core, events);
    require(
        core.pushLidar(makeSessionFrame(1.0)).status ==
                InputStatus::kAccepted &&
            core.pushLidar(makeSessionFrame(0.0)).status ==
                InputStatus::kAccepted,
        "pre-anchor LiDAR rollback was rejected");
    require(core.state().session_id == 1, "LiDAR rollback changed ID");
    core.stop();
  }
  {
    resetCoreTestHooks();
    EventRecorder events;
    FastLioCore core(makeValidCoreConfig());
    startSessionCore(core, events);
    require(
        core.pushImu(makeSessionImu(1.0)).status ==
                InputStatus::kAccepted &&
            core.pushImu(makeSessionImu(0.0)).status ==
                InputStatus::kAccepted &&
            core.pushImu(makeSessionImu(0.1)).status ==
                InputStatus::kAccepted,
        "pre-anchor IMU rollback/gap was rejected");
    require(core.state().session_id == 1, "IMU epoch change changed ID");
    core.stop();
  }
  {
    resetCoreTestHooks();
    EventRecorder events;
    FastLioCoreConfig config = makeValidCoreConfig();
    config.frontend.max_imu_samples = 1;
    FastLioCore core(config);
    startSessionCore(core, events);
    require(
        core.pushImu(makeSessionImu(0.0)).status ==
                InputStatus::kAccepted &&
            core.pushImu(makeSessionImu(0.01)).status ==
                InputStatus::kAccepted,
        "pre-anchor IMU capacity trigger was rejected");
    require(core.state().session_id == 1, "IMU capacity changed ID");
    core.stop();
  }
}

// Verifies pre-anchor eviction and self-sync preserve the cold session.
void verifyPreAnchorLidarPolicies() {
  {
    resetCoreTestHooks();
    EventRecorder events;
    FastLioCoreConfig config = makeValidCoreConfig();
    config.frontend.max_lidar_frames_including_pending = 2;
    FastLioCore core(config);
    startSessionCore(core, events);
    blockNextLifecyclePoint(LifecycleBlockPoint::kPreprocessing);
    require(
        core.pushLidar(makeSessionFrame(0.0)).status ==
            InputStatus::kAccepted,
        "pre-anchor eviction source was rejected");
    waitForCoreTestBlock();
    require(
        core.pushLidar(makeSessionFrame(0.1)).status ==
                InputStatus::kAccepted &&
            core.pushLidar(makeSessionFrame(0.2)).status ==
                InputStatus::kAccepted,
        "pre-anchor LiDAR eviction trigger was rejected");
    require(
        core.state().session_id == 1 &&
            core.state().inputs.evicted_lidar_frames == 1,
        "pre-anchor eviction changed ID or count");
    releaseCoreTestBlock();
    core.stop();
  }
  {
    resetCoreTestHooks();
    EventRecorder events;
    FastLioCoreConfig config = makeValidCoreConfig();
    config.frontend.self_sync_enabled = true;
    FastLioCore core(config);
    startSessionCore(core, events);
    require(
        core.pushImu(makeSessionImu(0.0)).status ==
                InputStatus::kAccepted &&
            core.pushLidar(makeSessionFrame(2.0)).status ==
                InputStatus::kAccepted,
        "pre-anchor self-sync trigger was rejected");
    require(core.state().session_id == 1, "self-sync changed pre-anchor ID");
    core.stop();
  }
}

// Verifies explicit pre-anchor loss rebuilds cold state without a new ID/event.
void verifyPreAnchorExternalLoss() {
  resetCoreTestHooks();
  EventRecorder events;
  FastLioCore core(makeValidCoreConfig());
  startSessionCore(core, events);
  require(
      core.notifyInputDiscontinuity(
          InputDiscontinuityReason::kExternalInputLoss).status ==
          InputStatus::kAccepted,
      "pre-anchor external loss was rejected");
  waitForSameIdRebuild();
  require(
      core.state().session_id == 1 && events.count() == 1,
      "pre-anchor external loss changed ID or emitted events");
  core.stop();
}

}  // namespace

// Runs every pre-anchor branch of the frozen input-disposition matrix.
void verifyFastLioCorePreAnchorSessionMatrix() {
  verifyPreAnchorInputRejection();
  verifyPreAnchorEpochChanges();
  verifyPreAnchorLidarPolicies();
  verifyPreAnchorExternalLoss();
}
