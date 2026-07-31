#include "fast_lio_core_integration_test_support.hpp"

#include "fast_lio_core_lifecycle_test_support.hpp"
#include "fast_lio_core_session_test_support.hpp"
#include "fast_lio_core_test_access.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <utility>
#include <variant>
#include <vector>

namespace {

using namespace fast_lio::core;
using namespace fast_lio::core::test;
using namespace fast_lio::core::testing;

// Returns the production configuration matching the frozen stationary input.
FastLioCoreConfig makeIntegrationConfig(
    const FrontendFixture& fixture,
    std::uint8_t output_mask) {
  FastLioCoreConfig config;
  config.frontend = fixture.config;
  config.mapping.scan_voxel_leaf_size = 0.25;
  config.result_queue_capacity = 1;
  config.outputs = {
      (output_mask & 0x01U) != 0,
      (output_mask & 0x02U) != 0,
      (output_mask & 0x04U) != 0,
      (output_mask & 0x08U) != 0,
      (output_mask & 0x10U) != 0};
  return config;
}

// Requires one synchronous frontend input to be retained without reset.
void requireReferenceAccepted(
    const PushResult& result,
    const char* input_kind) {
  require(
      result.status == PushStatus::kAccepted &&
          !result.reset_reason.has_value(),
      std::string("synchronous integration ") +
          input_kind + " was not accepted");
}

// Pushes one LiDAR frame and waits for the asynchronous worker to settle.
void pushAsyncLidar(
    FastLioCore& core,
    Mid360Frame frame) {
  const std::uint64_t prior_idle_waits =
      workerIdleWaitCount();
  require(
      core.pushLidar(std::move(frame)).status ==
          InputStatus::kAccepted,
      "asynchronous integration LiDAR was not accepted");
  waitForIntegrationWorkerCycle(prior_idle_waits);
}

// Pushes one IMU sample and waits for the asynchronous worker to settle.
void pushAsyncImu(
    FastLioCore& core,
    ImuSample sample) {
  const std::uint64_t prior_idle_waits =
      workerIdleWaitCount();
  require(
      core.pushImu(std::move(sample)).status ==
          InputStatus::kAccepted,
      "asynchronous integration IMU was not accepted");
  waitForIntegrationWorkerCycle(prior_idle_waits);
}

// Pushes four stationary samples completing the map-initialization frame.
void pushReferenceMapInitializationImu(
    SynchronousCoreReference& reference) {
  for (double time : {10.175, 10.185, 10.195, 10.205}) {
    requireReferenceAccepted(
        reference.pushImu(
            ImuSample{time, {0.0, 0.0, -9.81}, {}}),
        "IMU");
  }
}

// Pushes four stationary samples completing the asynchronous map frame.
void pushAsyncMapInitializationImu(FastLioCore& core) {
  for (double time : {10.175, 10.185, 10.195, 10.205}) {
    pushAsyncImu(
        core,
        ImuSample{time, {0.0, 0.0, -9.81}, {}});
  }
}

// Replays one complete fixed session through an already running core.
FrameResultLease replayAsynchronousSession(
    FastLioCore& core,
    const FrontendFixture& fixture,
    IntegrationResultQueue& results) {
  for (const FixtureEvent& event : fixture.events) {
    if (event.kind == FixtureEventKind::kLidar) {
      pushAsyncLidar(core, event.lidar);
    } else if (event.kind == FixtureEventKind::kImu) {
      pushAsyncImu(core, event.imu);
    }
  }

  pushAsyncLidar(
      core, makeIntegrationMappingFrame(10.16));
  pushAsyncMapInitializationImu(core);
  require(
      results.size() == 0,
      "map initialization produced an asynchronous result");

  for (double time : {10.215, 10.225}) {
    pushAsyncImu(
        core,
        ImuSample{time, {0.0, 0.0, -9.81}, {}});
  }
  require(
      results.size() == 0,
      "LiDAR pause produced an asynchronous result");

  pushAsyncLidar(
      core, makeIntegrationMappingFrame(10.20));
  for (double time : {10.235, 10.245}) {
    pushAsyncImu(
        core,
        ImuSample{time, {0.0, 0.0, -9.81}, {}});
  }
  return results.waitAndPop();
}

// Builds the all-product synchronous expected frame from frozen input.
ExpectedFrameResult buildSynchronousExpected(
    const FrontendFixture& fixture) {
  SynchronousCoreReference reference(
      makeIntegrationConfig(fixture, 0x1FU));
  std::size_t initializing_count = 0;
  std::size_t deferred_count = 0;
  std::size_t initialization_event_count = 0;

  for (const FixtureEvent& event : fixture.events) {
    if (event.kind == FixtureEventKind::kLidar) {
      requireReferenceAccepted(
          reference.pushLidar(event.lidar), "LiDAR");
      continue;
    }
    if (event.kind == FixtureEventKind::kImu) {
      requireReferenceAccepted(
          reference.pushImu(event.imu), "IMU");
      continue;
    }
    std::optional<MappingResult> result =
        reference.drain();
    if (!result.has_value()) {
      continue;
    }
    initializing_count +=
        result->status == MappingProcessStatus::kInitializing;
    deferred_count +=
        result->status ==
        MappingProcessStatus::kMapInitializationDeferred;
    initialization_event_count +=
        result->initialization_completed;
  }

  requireReferenceAccepted(
      reference.pushLidar(
          makeIntegrationMappingFrame(10.16)),
      "LiDAR");
  pushReferenceMapInitializationImu(reference);
  const std::optional<MappingResult> initialized =
      reference.drain();
  require(
      initialized.has_value() &&
          initialized->status ==
              MappingProcessStatus::kMapInitialized &&
          !initialized->output_eligible,
      "synchronous integration map did not initialize");

  for (double time : {10.215, 10.225}) {
    requireReferenceAccepted(
        reference.pushImu(
            ImuSample{time, {0.0, 0.0, -9.81}, {}}),
        "paused IMU");
  }
  require(
      !reference.drain().has_value(),
      "LiDAR pause manufactured a synchronous group");

  requireReferenceAccepted(
      reference.pushLidar(
          makeIntegrationMappingFrame(10.20)),
      "LiDAR");
  for (double time : {10.235, 10.245}) {
    requireReferenceAccepted(
        reference.pushImu(
            ImuSample{time, {0.0, 0.0, -9.81}, {}}),
        "IMU");
  }
  const std::optional<MappingResult> updated =
      reference.drain();
  require(
      initializing_count == 5 &&
          deferred_count == 1 &&
          initialization_event_count == 1 &&
          updated.has_value() &&
          updated->status == MappingProcessStatus::kUpdated &&
          updated->output_eligible,
      "synchronous integration stage sequence differs");
  return copyExpectedFrame(*updated);
}

// Replays the fixed input through one public asynchronous core.
FrameResultLease runAsynchronousMask(
    const FrontendFixture& fixture,
    std::uint8_t output_mask) {
  resetCoreTestHooks();
  EventRecorder events;
  IntegrationResultQueue results;
  FastLioCore core(
      makeIntegrationConfig(fixture, output_mask));
  require(
      core.setResultCallback(
          [&results](FrameResultLease&& lease) {
            results.push(std::move(lease));
          }) &&
          core.setEventCallback(
              [&events](const ControlEvent& event) {
                events.record(event);
              }),
      "integration callbacks were not registered");
  require(
      core.start().status == StartStatus::kSuccess,
      "integration core did not start");
  events.waitForCount(1);
  waitForWorkerIdle();

  std::uint64_t lidar_count = 0;
  std::uint64_t imu_count = 0;
  for (const FixtureEvent& event : fixture.events) {
    if (event.kind == FixtureEventKind::kLidar) {
      ++lidar_count;
    } else if (event.kind == FixtureEventKind::kImu) {
      ++imu_count;
    }
  }
  FrameResultLease result =
      replayAsynchronousSession(core, fixture, results);
  require(
      events.count() == 2,
      "initialization completion event was not delivered exactly once");

  lidar_count += 2;
  imu_count += 8;
  require(
      results.size() == 0 &&
          core.state().session_id == 1,
      "LiDAR pause changed session or produced a result");

  const CoreState state = core.state();
  const std::vector<ControlEvent> event_values =
      events.snapshot();
  require(
      event_values.size() == 2 &&
          std::holds_alternative<SessionStarted>(
              event_values[0]) &&
          std::get<SessionStarted>(
              event_values[0]).session_id == 1 &&
          std::holds_alternative<
              ImuInitializationCompleted>(
              event_values[1]) &&
          std::get<ImuInitializationCompleted>(
              event_values[1]).session_id == 1 &&
          std::abs(
              std::get<ImuInitializationCompleted>(
                  event_values[1])
                      .lidar_end_time_seconds -
              10.12) <= 1e-12 &&
          state.lifecycle == CoreLifecycle::kRunning &&
          state.session_id == 1 &&
          state.inputs.accepted_lidar_frames == lidar_count &&
          state.inputs.accepted_imu_samples == imu_count &&
          state.inputs.rejected_lidar_frames == 0 &&
          state.inputs.rejected_imu_samples == 0 &&
          state.outputs.delivered_frame_results == 1 &&
          state.outputs.pool_exhausted_frame_results == 0 &&
          state.outputs.attempted_control_events == 2 &&
          !state.terminal_fault.has_value() &&
          !state.event_delivery_failed,
      "asynchronous integration state or event sequence differs");
  core.stop();
  return result;
}

// Verifies a post-anchor interruption cold-starts session 2 numerically.
void verifyInterruptionRebuild(
    const FrontendFixture& fixture,
    const ExpectedFrameResult& expected) {
  resetCoreTestHooks();
  EventRecorder events;
  IntegrationResultQueue results;
  FastLioCore core(makeIntegrationConfig(fixture, 0x1FU));
  require(
      core.setResultCallback(
          [&results](FrameResultLease&& lease) {
            results.push(std::move(lease));
          }) &&
          core.setEventCallback(
              [&events](const ControlEvent& event) {
                events.record(event);
              }) &&
          core.start().status == StartStatus::kSuccess,
      "rebuild integration core did not start");
  events.waitForCount(1);
  waitForWorkerIdle();

  FrameResultLease first =
      replayAsynchronousSession(core, fixture, results);
  events.waitForCount(2);
  requireFrameMatches(*first, expected, 0x1FU, 1);
  first = {};

  require(
      core.notifyInputDiscontinuity(
              InputDiscontinuityReason::kExternalInputLoss)
              .status == InputStatus::kAccepted,
      "integration discontinuity was not accepted");
  events.waitForCount(4);
  waitForSessionId(core, 2);

  FrameResultLease second =
      replayAsynchronousSession(core, fixture, results);
  events.waitForCount(5);
  requireFrameMatches(*second, expected, 0x1FU, 2);
  const std::vector<ControlEvent> values = events.snapshot();
  require(
      values.size() == 5 &&
          std::holds_alternative<SessionInterrupted>(values[2]) &&
          std::get<SessionInterrupted>(values[2]).old_session_id == 1 &&
          std::get<SessionInterrupted>(values[2]).new_session_id == 2 &&
          std::get<SessionInterrupted>(values[2]).reason ==
              SessionInterruptionReason::kExternalInputLoss &&
          std::holds_alternative<SessionStarted>(values[3]) &&
          std::get<SessionStarted>(values[3]).session_id == 2 &&
          std::holds_alternative<
              ImuInitializationCompleted>(values[4]) &&
          std::get<ImuInitializationCompleted>(
              values[4]).session_id == 2 &&
          core.state().outputs.delivered_frame_results == 2 &&
          core.state().inputs.input_discontinuities == 1 &&
          core.state().lifecycle == CoreLifecycle::kRunning,
      "integration rebuild event or state sequence differs");
  core.stop();
}

}  // namespace

// Verifies every output mask against one fixed synchronous numerical result.
void verifyFastLioCoreNumericIntegration() {
  const FrontendFixture fixture =
      loadFrontendFixture(
          "legacy_stationary_initialization");
  const ExpectedFrameResult expected =
      buildSynchronousExpected(fixture);
  for (std::uint8_t mask = 0; mask <= 0x1FU; ++mask) {
    FrameResultLease result =
        runAsynchronousMask(fixture, mask);
    require(
        static_cast<bool>(result),
        "integration callback returned an empty lease");
    requireFrameMatches(*result, expected, mask, 1);
  }
  verifyInterruptionRebuild(fixture, expected);
}
