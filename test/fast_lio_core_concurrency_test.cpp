#include "fast_lio_core_lifecycle_test_support.hpp"
#include "fast_lio_core_test_access.hpp"

#include <chrono>
#include <condition_variable>
#include <exception>
#include <future>
#include <iostream>
#include <limits>
#include <mutex>
#include <thread>

namespace {

using namespace fast_lio::core;
using namespace fast_lio::core::test;
using namespace fast_lio::core::testing;

constexpr auto kConcurrencyTimeout = std::chrono::seconds(5);

// Returns one finite frame that preprocesses to one zero-duration point.
Mid360Frame makeFrame(double timestamp_seconds) {
  return Mid360Frame{
      timestamp_seconds,
      {{1.0F, 0.0F, 0.0F, 1, 0x10, 0, 0}}};
}

// Returns one finite native-unit IMU sample.
ImuSample makeImu(double timestamp_seconds) {
  return ImuSample{
      timestamp_seconds,
      {0.0, 0.0, 1.0},
      {0.0, 0.0, 0.0}};
}

// Waits until one worker snapshot predicate becomes true.
template <typename Predicate>
void waitForWorkerSnapshot(Predicate predicate) {
  const auto deadline =
      std::chrono::steady_clock::now() + kConcurrencyTimeout;
  while (!predicate(coreWorkerTestSnapshot())) {
    require(
        std::chrono::steady_clock::now() < deadline,
        "worker-stage observation timed out");
    std::this_thread::yield();
  }
}

// Starts one core and waits until its initial event callback completes.
void startCore(FastLioCore& core, EventRecorder& events) {
  registerRequiredCallbacks(
      core,
      [&events](const ControlEvent& event) { events.record(event); });
  require(
      core.start().status == StartStatus::kSuccess,
      "concurrency core did not start");
  events.waitForCount(1);
}

// Verifies public input counters and pre-anchor reset/rejection acceptance.
void verifyInputStatusesAndCounters() {
  resetCoreTestHooks();
  EventRecorder events;
  FastLioCore core(makeValidCoreConfig());
  startCore(core, events);

  require(
      core.pushImu(makeImu(1.0)).status == InputStatus::kAccepted,
      "finite IMU was not accepted");
  require(
      core.pushImu(makeImu(0.0)).status == InputStatus::kAccepted,
      "pre-anchor rollback trigger was not accepted");
  ImuSample invalid = makeImu(0.01);
  invalid.specific_force_g[0] =
      std::numeric_limits<double>::quiet_NaN();
  require(
      core.pushImu(invalid).status == InputStatus::kRejected,
      "non-finite IMU was not rejected");
  require(
      core.notifyInputDiscontinuity(
          InputDiscontinuityReason::kExternalInputLoss).status ==
          InputStatus::kAccepted,
      "external discontinuity was not accepted");

  const CoreState state = core.state();
  require(
      state.inputs.accepted_imu_samples == 2 &&
          state.inputs.rejected_imu_samples == 1 &&
          state.inputs.input_discontinuities == 1,
      "public input counters differ");
  core.stop();
}

// Verifies LiDAR and IMU calls can enter concurrently without corrupting counts.
void verifyConcurrentInput() {
  resetCoreTestHooks();
  EventRecorder events;
  FastLioCore core(makeValidCoreConfig());
  startCore(core, events);

  InputResult lidar_result;
  InputResult imu_result;
  std::thread lidar([&] {
    lidar_result = core.pushLidar(makeFrame(0.0));
  });
  std::thread imu([&] {
    imu_result = core.pushImu(makeImu(0.0));
  });
  lidar.join();
  imu.join();
  require(
      lidar_result.status == InputStatus::kAccepted &&
          imu_result.status == InputStatus::kAccepted,
      "concurrent finite input was not accepted");
  const CoreState state = core.state();
  require(
      state.inputs.accepted_lidar_frames == 1 &&
          state.inputs.accepted_imu_samples == 1,
      "concurrent input counters differ");
  core.stop();
}

// Verifies an input call completes while preprocessing owns no runtime lock.
void verifyInputDuringPreprocessing() {
  resetCoreTestHooks();
  EventRecorder events;
  FastLioCore core(makeValidCoreConfig());
  startCore(core, events);
  blockNextLifecyclePoint(LifecycleBlockPoint::kPreprocessing);
  require(
      core.pushLidar(makeFrame(1.0)).status == InputStatus::kAccepted,
      "preprocessing source frame was rejected");
  waitForCoreTestBlock();

  std::mutex mutex;
  std::condition_variable condition;
  bool completed = false;
  InputResult result;
  std::thread input([&] {
    result = core.pushImu(makeImu(1.0));
    std::lock_guard<std::mutex> lock(mutex);
    completed = true;
    condition.notify_all();
  });
  {
    std::unique_lock<std::mutex> lock(mutex);
    const bool completed_before_release = condition.wait_until(
        lock,
        std::chrono::system_clock::now() + kConcurrencyTimeout,
        [&completed] { return completed; });
    if (!completed_before_release) {
      releaseCoreTestBlock();
      input.join();
      require(false, "input waited for preprocessing");
    }
  }
  input.join();
  require(
      result.status == InputStatus::kAccepted,
      "input during preprocessing was not accepted");
  releaseCoreTestBlock();
  waitForWorkerSnapshot(
      [](const CoreWorkerTestSnapshot& snapshot) {
        return snapshot.preprocessing_completed == 1;
      });
  core.stop();
}

// Verifies an epoch change during preprocessing discards one stale candidate.
void verifyEpochChangeDuringPreprocessing() {
  resetCoreTestHooks();
  EventRecorder events;
  FastLioCore core(makeValidCoreConfig());
  startCore(core, events);
  blockNextLifecyclePoint(LifecycleBlockPoint::kPreprocessing);
  require(
      core.pushLidar(makeFrame(1.0)).status == InputStatus::kAccepted,
      "epoch-change source frame was rejected");
  waitForCoreTestBlock();
  require(
      core.pushLidar(makeFrame(0.0)).status == InputStatus::kAccepted,
      "rollback trigger during preprocessing was rejected");
  releaseCoreTestBlock();
  waitForWorkerSnapshot(
      [](const CoreWorkerTestSnapshot& snapshot) {
        return snapshot.preprocessing_commit_discarded == 1;
      });
  core.stop();
}

// Verifies stop cancels raw work before preprocessing starts.
void verifyStopAfterRawExtraction() {
  resetCoreTestHooks();
  EventRecorder events;
  FastLioCore core(makeValidCoreConfig());
  startCore(core, events);
  blockNextLifecyclePoint(LifecycleBlockPoint::kRawLidarExtracted);
  require(
      core.pushLidar(makeFrame(1.0)).status == InputStatus::kAccepted,
      "raw-stop source frame was rejected");
  waitForCoreTestBlock();
  auto stopped =
      std::async(std::launch::async, [&core] { core.stop(); });
  waitForLifecycle(core, CoreLifecycle::kStopping);
  releaseCoreTestBlock();
  stopped.get();
  const CoreWorkerTestSnapshot snapshot = coreWorkerTestSnapshot();
  require(
      snapshot.raw_lidar_canceled == 1 &&
          snapshot.preprocessing_started == 0,
      "raw extraction continued into preprocessing after stop");
}

// Verifies stop lets entered preprocessing finish.
void verifyStopDuringPreprocessing() {
  resetCoreTestHooks();
  EventRecorder events;
  FastLioCore core(makeValidCoreConfig());
  startCore(core, events);
  blockNextLifecyclePoint(LifecycleBlockPoint::kPreprocessing);
  require(
      core.pushLidar(makeFrame(1.0)).status == InputStatus::kAccepted,
      "preprocessing-stop source frame was rejected");
  waitForCoreTestBlock();
  auto stopped =
      std::async(std::launch::async, [&core] { core.stop(); });
  waitForLifecycle(core, CoreLifecycle::kStopping);
  releaseCoreTestBlock();
  stopped.get();
  const CoreWorkerTestSnapshot snapshot = coreWorkerTestSnapshot();
  require(
      snapshot.preprocessing_started == 1 &&
          snapshot.preprocessing_completed == 1,
      "entered preprocessing did not finish before stop");
}

// Verifies stop discards a ready group before it can reach mapping.
void verifyStopBeforeMapping() {
  resetCoreTestHooks();
  EventRecorder events;
  FastLioCore core(makeValidCoreConfig());
  startCore(core, events);
  blockNextLifecyclePoint(
      LifecycleBlockPoint::kGroupReadyBeforeMapping);
  require(
      core.pushLidar(makeFrame(0.0)).status == InputStatus::kAccepted &&
          core.pushImu(makeImu(0.0)).status == InputStatus::kAccepted,
      "group-stop input was rejected");
  waitForCoreTestBlock();
  auto stopped =
      std::async(std::launch::async, [&core] { core.stop(); });
  waitForLifecycle(core, CoreLifecycle::kStopping);
  releaseCoreTestBlock();
  stopped.get();
  const CoreWorkerTestSnapshot snapshot = coreWorkerTestSnapshot();
  require(
      snapshot.groups_canceled_before_mapping == 1 &&
          snapshot.mapping_started == 0,
      "ready group entered mapping after stop");
}

// Verifies stop lets an entered mapping call finish without result delivery.
void verifyStopDuringMapping() {
  resetCoreTestHooks();
  EventRecorder events;
  FastLioCore core(makeValidCoreConfig());
  startCore(core, events);
  require(
      core.pushLidar(makeFrame(0.0)).status == InputStatus::kAccepted &&
          core.pushImu(makeImu(0.0)).status == InputStatus::kAccepted,
      "anchor group input was rejected");
  waitForWorkerSnapshot(
      [](const CoreWorkerTestSnapshot& snapshot) {
        return snapshot.anchored_groups == 1;
      });

  blockNextLifecyclePoint(LifecycleBlockPoint::kMapping);
  require(
      core.pushLidar(makeFrame(0.01)).status == InputStatus::kAccepted &&
          core.pushImu(makeImu(0.01)).status == InputStatus::kAccepted,
      "mapping group input was rejected");
  waitForCoreTestBlock();
  auto stopped =
      std::async(std::launch::async, [&core] { core.stop(); });
  waitForLifecycle(core, CoreLifecycle::kStopping);
  releaseCoreTestBlock();
  stopped.get();
  const CoreWorkerTestSnapshot snapshot = coreWorkerTestSnapshot();
  require(
      snapshot.mapping_started == 1 &&
          snapshot.mapping_completed == 1 &&
          core.state().outputs.delivered_frame_results == 0,
      "entered mapping did not finish or delivered after stop");
}

}  // namespace

// Runs the real input/preprocessing/group/mapping concurrency contract.
int main() {
  try {
    verifyInputStatusesAndCounters();
    verifyConcurrentInput();
    verifyInputDuringPreprocessing();
    verifyEpochChangeDuringPreprocessing();
    verifyStopAfterRawExtraction();
    verifyStopDuringPreprocessing();
    verifyStopBeforeMapping();
    verifyStopDuringMapping();
    std::cout << "FastLioCore concurrency contract passed\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "FastLioCore concurrency contract failed: "
              << error.what() << '\n';
    return 1;
  }
}
