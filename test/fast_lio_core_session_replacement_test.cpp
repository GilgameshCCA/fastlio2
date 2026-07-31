#include "fast_lio_core_session_test_support.hpp"
#include "fast_lio_core_test_access.hpp"

#include <chrono>
#include <functional>
#include <limits>
#include <thread>

namespace {

using namespace fast_lio::core;
using namespace fast_lio::core::test;
using namespace fast_lio::core::testing;

// Expected D4-8 payload admitted to one fresh session.
enum class ExpectedBootstrap {
  kNone,
  kLidar,
  kImu,
};

// Runs one anchored transition and verifies its public ordered event batch.
void verifySimpleReplacement(
    const FastLioCoreConfig& config,
    SessionInterruptionReason reason,
    const std::function<InputResult(FastLioCore&)>& trigger,
    InputStatus trigger_status = InputStatus::kAccepted,
    ExpectedBootstrap expected_bootstrap =
        ExpectedBootstrap::kNone) {
  resetCoreTestHooks();
  EventRecorder events;
  FastLioCore core(config);
  startSessionCore(core, events);
  anchorSession(core);
  require(
      trigger(core).status == trigger_status,
      "anchored transition trigger status differs");
  events.waitForCount(3);
  waitForSessionId(core, 2);
  requireSessionTransition(events, 1, 2, reason);
  const CoreWorkerTestSnapshot snapshot =
      coreWorkerTestSnapshot();
  require(
      snapshot.lidar_bootstraps_applied ==
              (expected_bootstrap ==
                       ExpectedBootstrap::kLidar
                   ? 1U
                   : 0U) &&
          snapshot.imu_bootstraps_applied ==
              (expected_bootstrap ==
                       ExpectedBootstrap::kImu
                   ? 1U
                   : 0U),
      "replacement bootstrap kind or count differs");
  core.stop();
}

// Verifies rejection, raw rollback, gap, capacity, and external-loss reasons.
void verifySimplePostAnchorReasons() {
  verifySimpleReplacement(
      makeValidCoreConfig(),
      SessionInterruptionReason::kInputRejected,
      [](FastLioCore& core) {
        ImuSample invalid = makeSessionImu(0.01);
        invalid.specific_force_g[0] =
            std::numeric_limits<double>::quiet_NaN();
        return core.pushImu(invalid);
      },
      InputStatus::kRejected,
      ExpectedBootstrap::kNone);
  verifySimpleReplacement(
      makeValidCoreConfig(),
      SessionInterruptionReason::kLidarRawTimeRollback,
      [](FastLioCore& core) {
        return core.pushLidar(makeSessionFrame(-0.01));
      },
      InputStatus::kAccepted,
      ExpectedBootstrap::kLidar);
  verifySimpleReplacement(
      makeValidCoreConfig(),
      SessionInterruptionReason::kImuRawTimeRollback,
      [](FastLioCore& core) {
        return core.pushImu(makeSessionImu(-0.01));
      },
      InputStatus::kAccepted,
      ExpectedBootstrap::kImu);
  verifySimpleReplacement(
      makeValidCoreConfig(),
      SessionInterruptionReason::kImuRawTimeGap,
      [](FastLioCore& core) {
        return core.pushImu(makeSessionImu(0.1));
      },
      InputStatus::kAccepted,
      ExpectedBootstrap::kImu);

  FastLioCoreConfig imu_capacity = makeValidCoreConfig();
  imu_capacity.frontend.max_imu_samples = 1;
  verifySimpleReplacement(
      imu_capacity,
      SessionInterruptionReason::kImuCapacity,
      [](FastLioCore& core) {
        require(
            core.pushImu(makeSessionImu(0.01)).status ==
                InputStatus::kAccepted,
            "IMU capacity setup was rejected");
        return core.pushImu(makeSessionImu(0.02));
      },
      InputStatus::kAccepted,
      ExpectedBootstrap::kImu);
  verifySimpleReplacement(
      makeValidCoreConfig(),
      SessionInterruptionReason::kExternalInputLoss,
      [](FastLioCore& core) {
        return core.notifyInputDiscontinuity(
            InputDiscontinuityReason::kExternalInputLoss);
      });
}

// Verifies an anchored ordinary IMU pause/resume remains in the same session.
void verifyPostAnchorContinuousPause() {
  resetCoreTestHooks();
  EventRecorder events;
  FastLioCore core(makeValidCoreConfig());
  startSessionCore(core, events);
  anchorSession(core);
  require(
      core.pushImu(makeSessionImu(0.01)).status ==
          InputStatus::kAccepted,
      "continuous pause/resume IMU was rejected");
  require(
      core.state().session_id == 1 && events.count() == 1,
      "ordinary continuous pause changed the session");
  core.stop();
}

// Verifies dynamic LiDAR capacity rejection hands the legal frame forward.
void verifyPostAnchorLidarCapacity() {
  resetCoreTestHooks();
  EventRecorder events;
  FastLioCoreConfig config = makeValidCoreConfig();
  config.frontend.max_lidar_frames_including_pending = 1;
  FastLioCore core(config);
  startSessionCore(core, events);
  anchorSession(core);
  blockNextLifecyclePoint(LifecycleBlockPoint::kPreprocessing);
  require(
      core.pushLidar(makeSessionFrame(0.1)).status ==
          InputStatus::kAccepted,
      "LiDAR capacity setup was rejected");
  waitForCoreTestBlock();
  require(
      core.pushLidar(makeSessionFrame(0.2)).status ==
          InputStatus::kAccepted,
      "legal LiDAR capacity trigger was not handed forward");
  releaseCoreTestBlock();
  events.waitForCount(3);
  requireSessionTransition(
      events, 1, 2, SessionInterruptionReason::kLidarCapacity);
  require(
      coreWorkerTestSnapshot().lidar_bootstraps_applied == 1,
      "LiDAR capacity trigger was not applied exactly once");
  core.stop();
}

// Verifies LiDAR eviction retains only the new legal trigger.
void verifyPostAnchorLidarEviction() {
  resetCoreTestHooks();
  EventRecorder events;
  FastLioCoreConfig config = makeValidCoreConfig();
  config.frontend.max_lidar_frames_including_pending = 2;
  FastLioCore core(config);
  startSessionCore(core, events);
  anchorSession(core);
  blockNextLifecyclePoint(LifecycleBlockPoint::kPreprocessing);
  require(
      core.pushLidar(makeSessionFrame(0.1)).status ==
          InputStatus::kAccepted,
      "LiDAR eviction setup was rejected");
  waitForCoreTestBlock();
  require(
      core.pushLidar(makeSessionFrame(0.2)).status ==
              InputStatus::kAccepted &&
          core.pushLidar(makeSessionFrame(0.3)).status ==
              InputStatus::kAccepted,
      "LiDAR eviction trigger was rejected");
  releaseCoreTestBlock();
  events.waitForCount(3);
  requireSessionTransition(
      events, 1, 2, SessionInterruptionReason::kLidarEviction);
  require(
      coreWorkerTestSnapshot().lidar_bootstraps_applied == 1,
      "LiDAR eviction trigger was not applied exactly once");
  core.stop();
}

// Verifies self-sync carries its trigger and automatic offset exactly once.
void verifyPostAnchorSelfSync() {
  resetCoreTestHooks();
  EventRecorder events;
  FastLioCoreConfig config = makeValidCoreConfig();
  config.frontend.self_sync_enabled = true;
  FastLioCore core(config);
  startSessionCore(core, events);
  anchorSession(core);
  require(
      core.pushLidar(makeSessionFrame(2.0)).status ==
          InputStatus::kAccepted,
      "anchored self-sync trigger was rejected");
  events.waitForCount(3);
  waitForSessionId(core, 2);
  requireSessionTransition(
      events, 1, 2,
      SessionInterruptionReason::kSelfSyncEstablished);
  require(
      coreWorkerTestSnapshot().self_sync_bootstraps_applied == 1,
      "self-sync bootstrap was not applied exactly once");

  const std::uint64_t prior_anchors =
      coreWorkerTestSnapshot().anchored_groups;
  require(
      core.pushImu(makeSessionImu(-0.1)).status ==
          InputStatus::kAccepted,
      "self-sync bootstrap grouping IMU was rejected");
  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (coreWorkerTestSnapshot().anchored_groups == prior_anchors) {
    require(
        std::chrono::steady_clock::now() < deadline,
        "self-sync bootstrap did not form one new-session anchor");
    std::this_thread::yield();
  }
  require(
      core.state().session_id == 2 && events.count() == 3,
      "self-sync bootstrap looped into another session");
  core.stop();
}

}  // namespace

// Runs every anchored replacement and legal-trigger handoff branch.
void verifyFastLioCoreSessionReplacements() {
  verifyPostAnchorContinuousPause();
  verifySimplePostAnchorReasons();
  verifyPostAnchorLidarCapacity();
  verifyPostAnchorLidarEviction();
  verifyPostAnchorSelfSync();
}
