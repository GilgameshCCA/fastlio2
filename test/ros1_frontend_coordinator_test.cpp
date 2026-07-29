#include "ros1_frontend_coordinator_test.hpp"

#include "imu_processor_initialization_test_access.hpp"
#include "ros1/frontend_pipeline.hpp"

#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>

namespace {

using fast_lio::core::FrontendCounters;
using fast_lio::core::ImuProcessResult;
using fast_lio::core::ImuProcessStatus;
using fast_lio::core::ImuProcessor;
using fast_lio::core::ImuProcessorInitializationTestAccess;
using fast_lio::core::MeasurementGroup;
using fast_lio::core::MeasurementResult;
using fast_lio::core::MeasurementStatus;
using fast_lio::core::PushResult;
using fast_lio::core::PushStatus;
using fast_lio::core::ResetReason;
using fast_lio::ros1::EpochCoordinatorState;
using fast_lio::ros1::MeasurementAction;
using fast_lio::ros1::ProcessAction;
using fast_lio::ros1::SpinAction;

// Stops the coordinator contract test with one precise diagnostic.
void require(bool condition, const std::string& message) {
  if (!condition) {
    throw std::runtime_error(message);
  }
}

// Creates one valid frontend push observation for coordinator tests.
PushResult makePushResult(
    PushStatus status,
    std::uint64_t epoch_id,
    std::optional<ResetReason> reset_reason = std::nullopt) {
  return PushResult{
      status, epoch_id, reset_reason, FrontendCounters{}};
}

// Creates one exclusive ready measurement with the requested epoch and times.
MeasurementResult makeReadyMeasurement(
    std::uint64_t epoch_id,
    double begin_time,
    double end_time) {
  MeasurementGroup group{
      epoch_id,
      begin_time,
      end_time,
      std::make_unique<MeasurementGroup::PointCloud>(),
      {}};
  return MeasurementResult{
      MeasurementStatus::kReady, epoch_id, std::move(group)};
}

// Verifies node parameter values map once into the complete core configuration.
void verifyParameterMapping() {
  const auto config = fast_lio::ros1::makeSensorFrontendConfig(
      true, 8, 0.25, 7, true, -0.125);
  require(config.preprocessing.feature_enabled, "feature flag did not map");
  require(config.preprocessing.scan_lines == 8, "scan lines did not map");
  require(config.preprocessing.blind == 0.25, "blind distance did not map");
  require(
      config.preprocessing.point_filter_num == 7,
      "point filter did not map");
  require(config.self_sync_enabled, "self-sync flag did not map");
  require(
      config.fixed_lidar_to_imu_offset_seconds == -0.125,
      "fixed time offset did not map");
  require(
      config.max_lidar_frames_including_pending == 20 &&
          config.max_points_per_frame == 80000 &&
          config.max_points_including_pending == 400000 &&
          config.max_imu_samples == 1000,
      "parameter mapping changed fixed inclusive capacity defaults");
}

// Verifies one startup self-sync F is reduced only after the complete spin.
void verifyStartupSelfSync() {
  EpochCoordinatorState state;
  fast_lio::ros1::recordFrontendPushResult(
      state,
      makePushResult(
          PushStatus::kAccepted,
          1,
          ResetReason::kSelfSyncEstablished));
  require(
      state.frontend_epoch_id == 0 && !state.fault_latched,
      "callback-side recording coordinated an event early");
  require(
      fast_lio::ros1::coordinateAfterSpinOnce(state) ==
          SpinAction::kContinue,
      "startup self-sync did not remain legal");
  require(
      state.frontend_epoch_id == 1 && !state.fault_latched,
      "startup self-sync did not retain the latest epoch");
}

// Verifies the startup exception is limited to self-sync, not every F.
void verifyOtherStartupResetLatchesFault() {
  EpochCoordinatorState state;
  fast_lio::ros1::recordFrontendPushResult(
      state,
      makePushResult(
          PushStatus::kAccepted,
          1,
          ResetReason::kImuRawTimeGap));
  require(
      fast_lio::ros1::coordinateAfterSpinOnce(state) ==
          SpinAction::kFaultLatched,
      "non-self-sync startup F did not latch X");
}

// Verifies startup rejection/eviction are recorded without expanding X.
void verifyStartupInputLossDoesNotLatchFault() {
  EpochCoordinatorState state;
  fast_lio::ros1::recordAdapterRejection(state);
  fast_lio::ros1::recordFrontendPushResult(
      state,
      makePushResult(PushStatus::kAcceptedWithLidarEviction, 0));
  require(
      fast_lio::ros1::coordinateAfterSpinOnce(state) ==
          SpinAction::kContinue,
      "startup rejection or eviction unexpectedly latched X");
  require(
      state.adapter_rejection_count == 1,
      "adapter rejection count was not retained");
}

// Verifies all post-start input-loss and epoch events latch X.
void verifyPostStartEventsLatchFault() {
  {
    EpochCoordinatorState state;
    state.processor_received_group = true;
    fast_lio::ros1::recordAdapterRejection(state);
    require(
        fast_lio::ros1::coordinateAfterSpinOnce(state) ==
            SpinAction::kFaultLatched,
        "post-start adapter rejection did not latch X");
  }
  {
    EpochCoordinatorState state;
    state.processor_received_group = true;
    fast_lio::ros1::recordFrontendPushResult(
        state, makePushResult(PushStatus::kRejected, 4));
    require(
        fast_lio::ros1::coordinateAfterSpinOnce(state) ==
            SpinAction::kFaultLatched,
        "post-start frontend rejection did not latch X");
  }
  {
    EpochCoordinatorState state;
    state.processor_received_group = true;
    fast_lio::ros1::recordFrontendPushResult(
        state,
        makePushResult(PushStatus::kAcceptedWithLidarEviction, 4));
    require(
        fast_lio::ros1::coordinateAfterSpinOnce(state) ==
            SpinAction::kFaultLatched,
        "post-start LiDAR eviction did not latch X");
  }
  {
    EpochCoordinatorState state;
    state.processor_received_group = true;
    fast_lio::ros1::recordFrontendPushResult(
        state,
        makePushResult(
            PushStatus::kAccepted, 5, ResetReason::kImuRawTimeGap));
    require(
        fast_lio::ros1::coordinateAfterSpinOnce(state) ==
            SpinAction::kFaultLatched,
        "post-start epoch interruption did not latch X");
  }
  {
    EpochCoordinatorState state;
    state.processor_received_group = true;
    fast_lio::ros1::recordFrontendPushResult(
        state,
        makePushResult(
            PushStatus::kAccepted,
            5,
            ResetReason::kSelfSyncEstablished));
    require(
        fast_lio::ros1::coordinateAfterSpinOnce(state) ==
            SpinAction::kFaultLatched,
        "post-start self-sync interruption did not latch X");
  }
}

// Verifies same-spin events are all retained and X dominates F.
void verifySameSpinPriority() {
  EpochCoordinatorState state;
  state.frontend_epoch_id = 8;
  fast_lio::ros1::recordFrontendPushResult(
      state,
      makePushResult(
          PushStatus::kAccepted,
          9,
          ResetReason::kImuRawTimeGap));
  fast_lio::ros1::recordFrontendPushResult(
      state,
      makePushResult(
          PushStatus::kAccepted,
          10,
          ResetReason::kSelfSyncEstablished));

  require(
      fast_lio::ros1::coordinateAfterSpinOnce(state) ==
          SpinAction::kFaultLatched,
      "same-spin X did not dominate F");
  require(
      state.frontend_epoch_id == 10,
      "same-spin reduction did not retain the latest epoch");
}

// Verifies first ready group skips processing and the next marks start first.
void verifyMeasurementOrder() {
  EpochCoordinatorState state;
  ImuProcessor processor;
  MeasurementResult first = makeReadyMeasurement(0, 10.0, 10.1);
  require(
      fast_lio::ros1::coordinateMeasurement(state, first, processor) ==
          MeasurementAction::kSkipFirst,
      "first ready group was not skipped");
  require(
      state.first_lidar_time_seconds.has_value() &&
          *state.first_lidar_time_seconds == 10.0 &&
          !state.first_measurement &&
          !state.processor_received_group,
      "first ready group changed processor-start state");
  require(
      ImuProcessorInitializationTestAccess::snapshot(processor)
              .first_lidar_time_seconds == 10.0,
      "first ready group did not synchronize the processor reference");

  MeasurementResult second = makeReadyMeasurement(0, 10.2, 10.3);
  require(
      fast_lio::ros1::coordinateMeasurement(state, second, processor) ==
          MeasurementAction::kProcess,
      "second ready group was not selected for processing");
  require(
      state.processor_received_group,
      "processor receipt was not recorded before the call");
}

// Verifies a first-group skip does not close or reopen the self-sync window.
void verifySelfSyncAfterFirstSkip() {
  EpochCoordinatorState state;
  ImuProcessor processor;
  MeasurementResult first = makeReadyMeasurement(0, 15.0, 15.1);
  require(
      fast_lio::ros1::coordinateMeasurement(state, first, processor) ==
          MeasurementAction::kSkipFirst,
      "first group setup failed");
  fast_lio::ros1::recordFrontendPushResult(
      state,
      makePushResult(
          PushStatus::kAccepted,
          1,
          ResetReason::kSelfSyncEstablished));
  require(
      fast_lio::ros1::coordinateAfterSpinOnce(state) ==
          SpinAction::kContinue,
      "self-sync after the skipped first group did not remain legal");
  require(
      state.first_lidar_time_seconds == 15.0 &&
          !state.first_measurement &&
          !state.processor_received_group,
      "startup self-sync reopened or changed the first-group branch");
}

// Verifies a same-epoch transport pause remains a non-mutating wait.
void verifyNotReadyPause() {
  EpochCoordinatorState state;
  ImuProcessor processor;
  state.frontend_epoch_id = 4;
  state.processor_received_group = true;
  const MeasurementResult not_ready{
      MeasurementStatus::kNotReady, 4, std::nullopt};
  require(
      fast_lio::ros1::coordinateMeasurement(
          state, not_ready, processor) ==
          MeasurementAction::kWait,
      "ordinary not-ready pause did not wait");
  require(
      state.frontend_epoch_id == 4 &&
          state.processor_received_group &&
          !state.fault_latched,
      "ordinary not-ready pause changed coordinator state");
}

// Verifies initialization and valid completion have distinct downstream paths.
void verifyProcessResults() {
  EpochCoordinatorState state;
  state.processor_received_group = true;
  const MeasurementResult initializing =
      makeReadyMeasurement(0, 20.0, 20.1);

  require(
      fast_lio::ros1::coordinateImuProcessResult(
          state,
          *initializing.measurement,
          ImuProcessResult{
              ImuProcessStatus::kInitializing,
              std::nullopt,
              true}) ==
          ProcessAction::kInitializingContinue,
      "legal initialization did not force an immediate continue");
  const MeasurementResult propagated =
      makeReadyMeasurement(0, 20.2, 20.3);
  require(
      fast_lio::ros1::coordinateImuProcessResult(
          state,
          *propagated.measurement,
          ImuProcessResult{
              ImuProcessStatus::kPropagatedToEnd, 20.3}) ==
          ProcessAction::kRunDownstream,
      "matching propagation completion blocked downstream");
  require(state.propagation_completed, "propagation state was not retained");
}

// Verifies a propagated runtime can never re-enter processor initialization.
void verifyRuntimeInitializationLatchesFault() {
  EpochCoordinatorState state;
  state.processor_received_group = true;
  state.propagation_completed = true;
  const MeasurementResult ready = makeReadyMeasurement(0, 25.0, 25.1);
  require(
      fast_lio::ros1::coordinateImuProcessResult(
          state,
          *ready.measurement,
          ImuProcessResult{
              ImuProcessStatus::kInitializing, std::nullopt}) ==
          ProcessAction::kFaultLatched,
      "runtime initialization did not latch X");
}

// Verifies every invalid processor result latches X before another fetch.
void verifyInvalidProcessResults() {
  const auto expectFault = [](
      const ImuProcessResult& result,
      const std::string& label) {
    EpochCoordinatorState state;
    ImuProcessor processor;
    state.processor_received_group = true;
    MeasurementResult ready = makeReadyMeasurement(0, 30.0, 30.1);
    require(
        fast_lio::ros1::coordinateImuProcessResult(
            state, *ready.measurement, result) ==
            ProcessAction::kFaultLatched,
        label + " did not latch X");
    MeasurementResult next = makeReadyMeasurement(0, 30.2, 30.3);
    require(
        fast_lio::ros1::coordinateMeasurement(
            state, next, processor) ==
            MeasurementAction::kFaultLatched,
        label + " allowed another group fetch");
  };

  expectFault(
      {ImuProcessStatus::kFault, std::nullopt},
      "processor fault");
  expectFault(
      {ImuProcessStatus::kPropagatedToEnd, std::nullopt},
      "missing processed end");
  expectFault(
      {ImuProcessStatus::kPropagatedToEnd, 30.1000000001},
      "mismatched processed end");
  expectFault(
      {
          ImuProcessStatus::kPropagatedToEnd,
          std::numeric_limits<double>::quiet_NaN(),
      },
      "non-finite processed end");
  expectFault(
      {ImuProcessStatus::kInitializing, 30.1},
      "initialization completion timestamp");
  expectFault(
      {ImuProcessStatus::kPropagatedToEnd, 30.1, true},
      "propagation with initialization-completed flag");
}

// Verifies a ready group from any other epoch is rejected before processing.
void verifyGroupEpochMismatch() {
  EpochCoordinatorState state;
  ImuProcessor processor;
  state.frontend_epoch_id = 3;
  MeasurementResult ready = makeReadyMeasurement(2, 40.0, 40.1);
  require(
      fast_lio::ros1::coordinateMeasurement(state, ready, processor) ==
          MeasurementAction::kFaultLatched,
      "group epoch mismatch did not latch X");
  require(!state.processor_received_group, "mismatched group reached processor");
}

}  // namespace

// Runs the focused production seam tests in contract order.
void runRos1FrontendCoordinatorTests() {
  verifyParameterMapping();
  verifyStartupSelfSync();
  verifyOtherStartupResetLatchesFault();
  verifyStartupInputLossDoesNotLatchFault();
  verifyPostStartEventsLatchFault();
  verifySameSpinPriority();
  verifyMeasurementOrder();
  verifySelfSyncAfterFirstSkip();
  verifyNotReadyPause();
  verifyProcessResults();
  verifyRuntimeInitializationLatchesFault();
  verifyInvalidProcessResults();
  verifyGroupEpochMismatch();
}
