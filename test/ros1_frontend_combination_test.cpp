#include "ros1_frontend_combination_test.hpp"

#include "ros1_frontend_combination_test_support.hpp"

#include <cmath>
#include <cstdint>

namespace {

using fast_lio::core::ImuProcessResult;
using fast_lio::core::ImuProcessStatus;
using fast_lio::core::MappingFaultReason;
using fast_lio::core::MappingProcessStatus;
using fast_lio::core::MeasurementResult;
using fast_lio::core::MeasurementStatus;
using fast_lio::core::PushResult;
using fast_lio::core::PushStatus;
using fast_lio::core::ResetReason;
using fast_lio::ros1::MeasurementAction;
using fast_lio::ros1::ProcessAction;
using fast_lio::ros1::SpinAction;
using fast_lio::ros1_combination_test::CombinationFixture;
using fast_lio::ros1_combination_test::CoordinatedMappingResult;
using fast_lio::ros1_combination_test::CoordinatedProcessResult;
using fast_lio::ros1_combination_test::kFixedOffsetNanoseconds;
using fast_lio::ros1_combination_test::kFrameStepNanoseconds;
using fast_lio::ros1_combination_test::kGravityAcceleration;
using fast_lio::ros1_combination_test::kMappingLidarSourcePoints;
using fast_lio::ros1_combination_test::kNanosecondsPerSecond;
using fast_lio::ros1_combination_test::kZeroAcceleration;
using fast_lio::ros1_combination_test::makeFixedOffsetConfig;
using fast_lio::ros1_combination_test::makeSelfSyncConfig;
using fast_lio::ros1_combination_test::processReady;
using fast_lio::ros1_combination_test::processMappingReady;
using fast_lio::ros1_combination_test::pushFixedOffsetPair;
using fast_lio::ros1_combination_test::require;
using fast_lio::ros1_combination_test::startFixedOffsetProcessing;
using fast_lio::ros1_combination_test::takeReady;

// Covers first skip, ten initialization groups, and exact propagation proof.
void verifyCompleteProductionPath() {
  CombinationFixture fixture(makeFixedOffsetConfig());
  const std::int64_t base = 100 * kNanosecondsPerSecond;

  pushFixedOffsetPair(fixture, base);
  require(
      fixture.finishSpin() == SpinAction::kContinue,
      "complete path first spin did not continue");
  (void)takeReady(
      fixture, MeasurementAction::kSkipFirst, "complete path first frame");

  for (int frame = 1; frame <= 10; ++frame) {
    const std::int64_t lidar_time =
        base + frame * kFrameStepNanoseconds;
    pushFixedOffsetPair(fixture, lidar_time);
    require(
        fixture.finishSpin() == SpinAction::kContinue,
        "complete path initialization spin did not continue");
    MeasurementResult measurement = takeReady(
        fixture,
        MeasurementAction::kProcess,
        "complete path initialization frame");
    const CoordinatedProcessResult processed =
        processReady(fixture, *measurement.measurement);
    require(
        processed.result.status == ImuProcessStatus::kInitializing &&
            !processed.result.processed_end_time_seconds.has_value() &&
            processed.result.initialization_completed == (frame == 10) &&
            processed.action == ProcessAction::kInitializingContinue,
        "initialization exposed an invalid completion result");
  }

  const std::int64_t propagation_time =
      base + 11 * kFrameStepNanoseconds;
  pushFixedOffsetPair(
      fixture, propagation_time, kGravityAcceleration, 0);
  require(
      fixture.finishSpin() == SpinAction::kContinue,
      "propagation spin did not continue");
  MeasurementResult propagated = takeReady(
      fixture, MeasurementAction::kProcess, "propagation frame");
  const CoordinatedProcessResult processed =
      processReady(fixture, *propagated.measurement);
  require(
      processed.result.status == ImuProcessStatus::kPropagatedToEnd &&
          processed.action == ProcessAction::kRunDownstream &&
          fixture.state().propagation_completed,
      "production coordinator rejected real propagation completion");
  require(
      fixture.output().empty(),
      "empty propagated cloud did not reach the simulated early continue");

  const std::int64_t invalid_time =
      base + 12 * kFrameStepNanoseconds;
  pushFixedOffsetPair(fixture, invalid_time);
  require(
      fixture.finishSpin() == SpinAction::kContinue,
      "invalid-proof setup spin did not continue");
  MeasurementResult invalid = takeReady(
      fixture, MeasurementAction::kProcess, "invalid-proof frame");
  ImuProcessResult invalid_proof =
      fixture.process(*invalid.measurement);
  require(
      invalid_proof.status == ImuProcessStatus::kPropagatedToEnd &&
          invalid_proof.processed_end_time_seconds.has_value(),
      "invalid-proof setup did not use a real propagated result");
  invalid_proof.processed_end_time_seconds.reset();
  require(
      fixture.coordinateProcess(*invalid.measurement, invalid_proof) ==
          ProcessAction::kFaultLatched &&
          fixture.state().fault_latched,
      "missing propagation proof did not latch X");
}

// Covers the actual ROS adapters through a successful MappingEngine update.
void verifyCompleteMappingEnginePath() {
  CombinationFixture fixture(makeFixedOffsetConfig());
  const std::int64_t base = 150 * kNanosecondsPerSecond;

  pushFixedOffsetPair(
      fixture,
      base,
      kGravityAcceleration,
      kMappingLidarSourcePoints);
  require(
      fixture.finishSpin() == SpinAction::kContinue,
      "mapping path first spin did not continue");
  (void)takeReady(
      fixture, MeasurementAction::kSkipFirst, "mapping path first frame");

  for (int frame = 1; frame <= 10; ++frame) {
    pushFixedOffsetPair(
        fixture,
        base + frame * kFrameStepNanoseconds,
        kGravityAcceleration,
        kMappingLidarSourcePoints);
    require(
        fixture.finishSpin() == SpinAction::kContinue,
        "mapping path initialization spin did not continue");
    MeasurementResult measurement = takeReady(
        fixture,
        MeasurementAction::kProcess,
        "mapping path initialization frame");
    const CoordinatedMappingResult processed =
        processMappingReady(fixture, *measurement.measurement);
    require(
        processed.result.status == MappingProcessStatus::kInitializing &&
            processed.result.fault == MappingFaultReason::kNone &&
            processed.result.initialization_completed == (frame == 10) &&
            processed.action == ProcessAction::kInitializingContinue,
        "mapping path initialization result changed");
  }

  pushFixedOffsetPair(
      fixture,
      base + 11 * kFrameStepNanoseconds,
      kGravityAcceleration,
      kMappingLidarSourcePoints);
  require(
      fixture.finishSpin() == SpinAction::kContinue,
      "mapping path map-build spin did not continue");
  MeasurementResult map_group = takeReady(
      fixture, MeasurementAction::kProcess, "mapping path map-build frame");
  const CoordinatedMappingResult initialized =
      processMappingReady(fixture, *map_group.measurement);
  require(
      initialized.result.status == MappingProcessStatus::kMapInitialized &&
          initialized.result.propagation.has_value() &&
          initialized.result.statistics.map_valid_point_count == 9 &&
          !initialized.result.output_eligible &&
          initialized.action == ProcessAction::kRunDownstream,
      "ROS-to-MappingEngine map initialization changed");

  pushFixedOffsetPair(
      fixture,
      base + 12 * kFrameStepNanoseconds,
      kGravityAcceleration,
      kMappingLidarSourcePoints);
  require(
      fixture.finishSpin() == SpinAction::kContinue,
      "mapping path update spin did not continue");
  MeasurementResult update_group = takeReady(
      fixture, MeasurementAction::kProcess, "mapping path update frame");
  const CoordinatedMappingResult updated =
      processMappingReady(fixture, *update_group.measurement);
  require(
      updated.result.status == MappingProcessStatus::kUpdated &&
          updated.result.fault == MappingFaultReason::kNone &&
          updated.result.propagation.has_value() &&
          updated.result.pre_update_state.has_value() &&
          updated.result.post_update_state.has_value() &&
          updated.result.output_eligible &&
          updated.result.undistorted_world.size == 9 &&
          updated.result.downsampled_world.size == 9 &&
          updated.result.undistorted_imu_body.size == 9 &&
          updated.action == ProcessAction::kRunDownstream &&
          fixture.state().propagation_completed,
      "complete ROS-to-MappingEngine update result changed");
}

// Verifies startup self-sync remains legal and permits later real processing.
void verifyStartupSelfSyncPath() {
  CombinationFixture fixture(makeSelfSyncConfig());
  const std::int64_t imu_time =
      10 * kNanosecondsPerSecond + 100000000;
  const std::int64_t lidar_time = 12 * kNanosecondsPerSecond;

  require(
      fixture.pushImu(imu_time).status == PushStatus::kAccepted,
      "startup self-sync seed IMU was rejected");
  const PushResult self_sync = fixture.pushLidar(lidar_time);
  require(
      self_sync.reset_reason == ResetReason::kSelfSyncEstablished,
      "startup self-sync event was not produced");
  require(
      fixture.finishSpin() == SpinAction::kContinue &&
          fixture.state().frontend_epoch_id == self_sync.epoch_id,
      "startup self-sync did not remain legal");

  require(
      fixture.pushImu(10 * kNanosecondsPerSecond).status ==
          PushStatus::kAccepted,
      "post-self-sync corrected IMU was rejected");
  require(
      fixture.finishSpin() == SpinAction::kContinue,
      "post-self-sync grouping spin did not continue");
  (void)takeReady(
      fixture, MeasurementAction::kSkipFirst, "self-sync first frame");

  require(
      fixture.pushLidar(lidar_time + kFrameStepNanoseconds).status ==
          PushStatus::kAccepted &&
          fixture.pushImu(
              10 * kNanosecondsPerSecond +
              kFrameStepNanoseconds).status == PushStatus::kAccepted,
      "self-sync processing pair was rejected");
  require(
      fixture.finishSpin() == SpinAction::kContinue,
      "self-sync processing spin did not continue");
  MeasurementResult measurement = takeReady(
      fixture, MeasurementAction::kProcess, "self-sync processing frame");
  const CoordinatedProcessResult processed =
      processReady(fixture, *measurement.measurement);
  require(
      processed.result.status == ImuProcessStatus::kInitializing &&
          processed.action == ProcessAction::kInitializingContinue,
      "legal startup self-sync did not permit real processing");
}

// Verifies D2-2 rejection and pending-aware eviction both latch runtime X.
void verifyLidarCapacityCoordination() {
  {
    CombinationFixture fixture(makeFixedOffsetConfig());
    const std::int64_t base = 200 * kNanosecondsPerSecond;
    startFixedOffsetProcessing(fixture, base);
    const PushResult rejected = fixture.pushLidar(
        base + 2 * kFrameStepNanoseconds,
        fixture.config().max_points_per_frame + 1);
    require(
        rejected.status == PushStatus::kRejected &&
            fixture.finishSpin() == SpinAction::kFaultLatched,
        "post-start oversized Livox frame did not latch X");
  }

  {
    CombinationFixture fixture(makeFixedOffsetConfig());
    const std::int64_t base = 210 * kNanosecondsPerSecond;
    startFixedOffsetProcessing(fixture, base);
    const std::int64_t pending_time =
        base + 2 * kFrameStepNanoseconds;
    require(
        fixture.pushLidar(pending_time).status == PushStatus::kAccepted &&
            fixture.finishSpin() == SpinAction::kContinue,
        "pending LiDAR setup failed");
    MeasurementResult wait = fixture.fetch();
    require(
        wait.status == MeasurementStatus::kNotReady &&
            !wait.measurement.has_value() &&
            fixture.coordinateMeasurement(wait) == MeasurementAction::kWait,
        "pending LiDAR did not remain a non-mutating wait");

    for (std::size_t index = 1;
         index < fixture.config().max_lidar_frames_including_pending;
         ++index) {
      require(
          fixture.pushLidar(pending_time).status ==
              PushStatus::kAccepted,
          "inclusive LiDAR frame capacity rejected early");
    }
    const PushResult evicted = fixture.pushLidar(pending_time);
    require(
        evicted.status == PushStatus::kAcceptedWithLidarEviction &&
            fixture.finishSpin() == SpinAction::kFaultLatched,
        "post-start LiDAR eviction did not latch X");
  }
}

// Verifies D2-3 accepts the inclusive IMU limit and faults on the next sample.
void verifyImuCapacityCoordination() {
  CombinationFixture fixture(makeFixedOffsetConfig());
  const std::int64_t base = 220 * kNanosecondsPerSecond;
  startFixedOffsetProcessing(fixture, base);
  const std::int64_t repeated_raw_time =
      base + kFrameStepNanoseconds + kFixedOffsetNanoseconds;

  for (std::size_t index = 0;
       index < fixture.config().max_imu_samples;
       ++index) {
    const PushResult accepted = fixture.pushImu(repeated_raw_time);
    require(
        accepted.status == PushStatus::kAccepted &&
            !accepted.reset_reason.has_value(),
        "inclusive IMU capacity rejected early");
  }
  require(
      fixture.finishSpin() == SpinAction::kContinue,
      "inclusive IMU capacity unexpectedly latched X");

  const PushResult overflow = fixture.pushImu(repeated_raw_time);
  require(
      overflow.status == PushStatus::kAccepted &&
          overflow.reset_reason == ResetReason::kImuCapacity &&
          fixture.finishSpin() == SpinAction::kFaultLatched,
      "first over-capacity IMU did not start an X epoch");
}

// Verifies D2-4 adapter rejection, rollback, gap, and self-sync runtime X.
void verifyRuntimeEpochFaults() {
  {
    CombinationFixture fixture(makeFixedOffsetConfig());
    const std::int64_t base = 230 * kNanosecondsPerSecond;
    startFixedOffsetProcessing(fixture, base);
    fixture.recordNonFiniteImuRejection(
        base + 2 * kFrameStepNanoseconds);
    require(
        fixture.finishSpin() == SpinAction::kFaultLatched,
        "post-start adapter rejection did not latch X");
  }

  {
    CombinationFixture fixture(makeFixedOffsetConfig());
    const std::int64_t base = 240 * kNanosecondsPerSecond;
    startFixedOffsetProcessing(fixture, base);
    const PushResult rollback = fixture.pushLidar(base);
    require(
        rollback.reset_reason == ResetReason::kLidarRawTimeRollback &&
            fixture.finishSpin() == SpinAction::kFaultLatched,
        "post-start LiDAR rollback did not latch X");
  }

  {
    CombinationFixture fixture(makeFixedOffsetConfig());
    const std::int64_t base = 250 * kNanosecondsPerSecond;
    startFixedOffsetProcessing(fixture, base);
    const PushResult rollback =
        fixture.pushImu(base + kFixedOffsetNanoseconds);
    require(
        rollback.reset_reason == ResetReason::kImuRawTimeRollback &&
            fixture.finishSpin() == SpinAction::kFaultLatched,
        "post-start IMU rollback did not latch X");
  }

  {
    CombinationFixture fixture(makeFixedOffsetConfig());
    const std::int64_t base = 260 * kNanosecondsPerSecond;
    startFixedOffsetProcessing(fixture, base);
    const std::int64_t maximum_gap_nanoseconds =
        static_cast<std::int64_t>(std::llround(
            fast_lio::core::kMaxRawImuIntervalSeconds *
            kNanosecondsPerSecond));
    const std::int64_t previous_raw_time =
        base + kFrameStepNanoseconds + kFixedOffsetNanoseconds;
    const PushResult boundary =
        fixture.pushImu(previous_raw_time + maximum_gap_nanoseconds);
    require(
        boundary.status == PushStatus::kAccepted &&
            !boundary.reset_reason.has_value() &&
            fixture.finishSpin() == SpinAction::kContinue,
        "inclusive raw IMU interval did not remain legal");
    const PushResult gap = fixture.pushImu(
        previous_raw_time + 2 * maximum_gap_nanoseconds + 1000);
    require(
        gap.reset_reason == ResetReason::kImuRawTimeGap &&
            fixture.finishSpin() == SpinAction::kFaultLatched,
        "open raw IMU gap did not latch X");
  }

  {
    CombinationFixture fixture(makeSelfSyncConfig());
    const std::int64_t base = 270 * kNanosecondsPerSecond;
    require(
        fixture.pushLidar(base).status == PushStatus::kAccepted &&
            fixture.pushImu(base).status == PushStatus::kAccepted &&
            fixture.finishSpin() == SpinAction::kContinue,
        "runtime self-sync first group setup failed");
    (void)takeReady(
        fixture, MeasurementAction::kSkipFirst, "runtime self-sync first");
    require(
        fixture.pushLidar(base + kFrameStepNanoseconds).status ==
                PushStatus::kAccepted &&
            fixture.pushImu(base + kFrameStepNanoseconds).status ==
                PushStatus::kAccepted &&
            fixture.finishSpin() == SpinAction::kContinue,
        "runtime self-sync processing setup failed");
    MeasurementResult processing = takeReady(
        fixture, MeasurementAction::kProcess, "runtime self-sync processing");
    const CoordinatedProcessResult processed =
        processReady(fixture, *processing.measurement);
    require(
        processed.action == ProcessAction::kInitializingContinue,
        "runtime self-sync processor setup failed");

    const PushResult self_sync =
        fixture.pushLidar(272 * kNanosecondsPerSecond);
    require(
        self_sync.reset_reason == ResetReason::kSelfSyncEstablished &&
            fixture.finishSpin() == SpinAction::kFaultLatched,
        "post-start self-sync did not latch X");
  }
}

// Verifies two real same-spin epochs retain the latest id and X dominates F.
void verifySameSpinEpochPriority() {
  CombinationFixture fixture(makeSelfSyncConfig());
  const std::int64_t imu_time = 300 * kNanosecondsPerSecond;
  require(
      fixture.pushImu(imu_time).status == PushStatus::kAccepted,
      "same-spin priority seed IMU was rejected");
  const PushResult gap =
      fixture.pushImu(imu_time + 4 * kFrameStepNanoseconds);
  const PushResult self_sync =
      fixture.pushLidar(302 * kNanosecondsPerSecond);
  require(
      gap.reset_reason == ResetReason::kImuRawTimeGap &&
          self_sync.reset_reason == ResetReason::kSelfSyncEstablished,
      "same-spin priority events were not both produced");
  require(
      fixture.finishSpin() == SpinAction::kFaultLatched &&
          fixture.state().frontend_epoch_id == self_sync.epoch_id,
      "same-spin X priority or latest epoch retention failed");
}

// Verifies a real processor fault latches X before a queued group is fetched.
void verifyMovedGroupProcessorFault() {
  CombinationFixture fixture(makeFixedOffsetConfig());
  const std::int64_t base = 320 * kNanosecondsPerSecond;
  pushFixedOffsetPair(fixture, base);
  require(
      fixture.finishSpin() == SpinAction::kContinue,
      "processor-fault first spin did not continue");
  (void)takeReady(
      fixture, MeasurementAction::kSkipFirst, "processor-fault first frame");
  const std::size_t fetches_before_fault = fixture.fetchCount();

  pushFixedOffsetPair(
      fixture,
      base + kFrameStepNanoseconds,
      kZeroAcceleration);
  pushFixedOffsetPair(
      fixture,
      base + 2 * kFrameStepNanoseconds);
  require(
      fixture.finishSpin() == SpinAction::kContinue,
      "processor-fault queued spin did not continue");
  MeasurementResult faulting = takeReady(
      fixture, MeasurementAction::kProcess, "processor-fault moved frame");
  const ImuProcessResult fault =
      fixture.process(*faulting.measurement);
  require(
      fault.status == ImuProcessStatus::kFault &&
          fixture.coordinateProcess(*faulting.measurement, fault) ==
              ProcessAction::kFaultLatched &&
          fixture.state().fault_latched &&
          fixture.fetchCount() == fetches_before_fault + 1,
      "real processor fault did not latch X before another fetch");
}

}  // namespace

// Runs deterministic task-5.3 frontend and full mapping combinations.
void runRos1FrontendCombinationTests() {
  fast_lio::ros1_combination_test::verifyNoProductionRecoverySurface();
  verifyCompleteProductionPath();
  verifyCompleteMappingEnginePath();
  verifyStartupSelfSyncPath();
  verifyLidarCapacityCoordination();
  verifyImuCapacityCoordination();
  verifyRuntimeEpochFaults();
  verifySameSpinEpochPriority();
  verifyMovedGroupProcessorFault();
}
