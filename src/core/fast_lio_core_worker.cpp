#include "fast_lio_core_impl.hpp"

#include <array>
#include <new>
#include <stdexcept>
#include <type_traits>
#include <utility>

namespace fast_lio {
namespace core {
namespace {

static_assert(
    std::is_nothrow_move_constructible<ControlEvent>::value,
    "fixed control-event delivery must not throw while moving");

// Maps the closed mapping-fault set into the installed terminal-fault set.
TerminalFaultReason terminalReason(MappingFaultReason reason) noexcept {
  switch (reason) {
    case MappingFaultReason::kInvalidInput:
      return TerminalFaultReason::kInvalidInput;
    case MappingFaultReason::kImuProcessing:
      return TerminalFaultReason::kImuProcessing;
    case MappingFaultReason::kPropagationProof:
      return TerminalFaultReason::kPropagationProof;
    case MappingFaultReason::kSourcePointCapacity:
      return TerminalFaultReason::kSourcePointCapacity;
    case MappingFaultReason::kMapCapacity:
      return TerminalFaultReason::kMapCapacity;
    case MappingFaultReason::kMapCommit:
      return TerminalFaultReason::kMapCommit;
    case MappingFaultReason::kNone:
      return TerminalFaultReason::kInternalInvariant;
  }
  return TerminalFaultReason::kInternalInvariant;
}

}  // namespace

// Latches one fault once and optionally commits its sole terminal event.
void FastLioCore::Impl::latchTerminalLocked(
    TerminalFaultReason reason,
    bool commit_event) {
  if (state_.terminal_fault.has_value()) {
    return;
  }
  state_.terminal_fault = reason;
  const bool may_commit_event =
      state_.lifecycle == CoreLifecycle::kRunning ||
      state_.lifecycle == CoreLifecycle::kTerminal;
  if (state_.lifecycle == CoreLifecycle::kRunning) {
    state_.lifecycle = CoreLifecycle::kTerminal;
  }
  if (commit_event && may_commit_event &&
      state_.session_id.has_value()) {
    (void)queueControlEventLocked(
        TerminalFault{*state_.session_id, reason});
  }
  lifecycle_condition_.notify_all();
}

// Appends one event without allocation, or reports an invariant overflow.
bool FastLioCore::Impl::queueControlEventLocked(
    ControlEvent event) noexcept {
  if (pending_control_events_.size() >=
          kMaximumPendingControlEvents ||
      pending_control_events_.capacity() <
          kMaximumPendingControlEvents) {
    return false;
  }
  pending_control_events_.emplace_back(std::move(event));
  return true;
}

// Attempts one already-committed control-event batch in exact vector order.
bool FastLioCore::Impl::deliverPendingControlEvents(
    std::unique_lock<std::mutex>& lock) {
  std::array<
      std::optional<ControlEvent>,
      kMaximumPendingControlEvents> events;
  const std::size_t event_count =
      pending_control_events_.size();
  for (std::size_t index = 0;
       index < event_count;
       ++index) {
    events[index].emplace(
        std::move(pending_control_events_[index]));
  }
  pending_control_events_.clear();
  const bool enter_initial_hook =
      initial_event_hook_pending_;
  initial_event_hook_pending_ = false;
  lock.unlock();

#ifdef FAST_LIO_CORE_TESTING
  if (enter_initial_hook) {
    testing::enterLifecycleBlock(
        testing::LifecycleBlockPoint::kBeforeInitialEventBatch);
  }
#else
  (void)enter_initial_hook;
#endif

  bool callback_failed = false;
  for (std::size_t index = 0;
       index < event_count;
       ++index) {
    lock.lock();
    ++state_.outputs.attempted_control_events;
    lock.unlock();
    try {
      event_callback_(*events[index]);
    } catch (...) {
      callback_failed = true;
      break;
    }
  }

  lock.lock();
  if (!callback_failed) {
    return true;
  }
  state_.event_delivery_failed = true;
  latchTerminalLocked(
      TerminalFaultReason::kEventCallbackException,
      false);
  return false;
}

// Attempts one committed result callback and maps an exception to terminal.
bool FastLioCore::Impl::deliverFrameResult(
    std::unique_lock<std::mutex>& lock,
    FrameResultLease& lease) {
  lock.unlock();
  bool callback_failed = false;
  try {
    result_callback_(std::move(lease));
  } catch (...) {
    callback_failed = true;
  }
  lock.lock();
  if (callback_failed) {
    latchTerminalLocked(
        TerminalFaultReason::kResultCallbackException);
    return false;
  }
  ++state_.outputs.delivered_frame_results;
  return true;
}

// Constructs and atomically commits one all-cold candidate session.
bool FastLioCore::Impl::processPendingSessionTransition(
    std::unique_lock<std::mutex>& lock) {
  PendingSessionTransition transition =
      std::move(*session_transition_pending_);
  session_transition_pending_.reset();
  session_transition_active_ = true;
  const std::uint64_t old_session_id =
      *state_.session_id;
  const bool has_lidar_bootstrap =
      transition.bootstrap.has_value() &&
      transition.bootstrap->lidar.has_value();
  const bool has_imu_bootstrap =
      transition.bootstrap.has_value() &&
      transition.bootstrap->imu.has_value();
  const bool has_self_sync_bootstrap =
      transition.bootstrap.has_value() &&
      transition.bootstrap->auto_offset_seconds.has_value();
  const bool increments_session_id =
      transition.increments_session_id;
  lock.unlock();

#ifdef FAST_LIO_CORE_TESTING
  testing::recordWorkerObservation(
      testing::CoreWorkerObservation::
          kSessionReplacementStarted);
  testing::enterLifecycleBlock(
      testing::LifecycleBlockPoint::kSessionReplacementConstruction);
#endif

  std::unique_ptr<EstimationSession> candidate;
  MapMemoryStatistics candidate_map_memory;
  try {
#ifdef FAST_LIO_CORE_TESTING
    if (testing::consumeStartupFailure(
            testing::StartupFailurePoint::
                kReplacementSessionConstruction)) {
      throw std::bad_alloc();
    }
#endif
    candidate = std::make_unique<EstimationSession>(
        config_, std::move(transition.bootstrap));
    candidate_map_memory = publicMapMemoryStatistics(
        candidate->mapMemoryStatistics());
  } catch (...) {
    lock.lock();
    session_transition_active_ = false;
    latchTerminalLocked(
        TerminalFaultReason::kInternalInvariant);
    return true;
  }

  lock.lock();
  if (worker_cancel_requested_) {
    session_transition_active_ = false;
    lock.unlock();
    candidate.reset();
    lock.lock();
    return false;
  }

  const std::uint64_t new_session_id =
      transition.increments_session_id
          ? old_session_id + 1
          : old_session_id;
  std::unique_ptr<EstimationSession> old_session =
      std::move(session_);
  session_ = std::move(candidate);
  state_.session_id = new_session_id;
  state_.map_memory = candidate_map_memory;
  session_transition_active_ = false;
  if (transition.increments_session_id) {
    const bool interruption_queued =
        queueControlEventLocked(
            SessionInterrupted{
                old_session_id,
                new_session_id,
                transition.reason});
    const bool start_queued =
        queueControlEventLocked(
            SessionStarted{new_session_id});
    if (!interruption_queued || !start_queued) {
      latchTerminalLocked(
          TerminalFaultReason::kInternalInvariant,
          false);
    }
  }
  lock.unlock();
#ifdef FAST_LIO_CORE_TESTING
  testing::enterLifecycleBlock(
      testing::LifecycleBlockPoint::
          kSessionReplacementCommittedBeforeOldRelease);
  testing::beginOldSessionReleaseMeasurement();
#endif
  old_session.reset();

#ifdef FAST_LIO_CORE_TESTING
  testing::recordWorkerObservation(
      testing::CoreWorkerObservation::
          kSessionReplacementCommitted);
  if (!increments_session_id) {
    testing::recordWorkerObservation(
        testing::CoreWorkerObservation::
            kSameIdSessionRebuild);
  }
  if (has_lidar_bootstrap) {
    testing::recordWorkerObservation(
        testing::CoreWorkerObservation::
            kLidarBootstrapApplied);
  }
  if (has_imu_bootstrap) {
    testing::recordWorkerObservation(
        testing::CoreWorkerObservation::
            kImuBootstrapApplied);
  }
  if (has_self_sync_bootstrap) {
    testing::recordWorkerObservation(
        testing::CoreWorkerObservation::
            kSelfSyncBootstrapApplied);
  }
#else
  (void)has_lidar_bootstrap;
  (void)has_imu_bootstrap;
  (void)has_self_sync_bootstrap;
  (void)increments_session_id;
#endif
  lock.lock();
  return true;
}

// Preprocesses one raw frame and returns with the runtime lock released.
bool FastLioCore::Impl::processPreprocessingTask(
    std::unique_lock<std::mutex>& lock,
    FrontendPreprocessingTask&& task) {
  const std::uint64_t preprocessing_session_id =
      *state_.session_id;
  EstimationSession* const preprocessing_session =
      session_.get();
  lock.unlock();
#ifdef FAST_LIO_CORE_TESTING
  testing::recordWorkerObservation(
      testing::CoreWorkerObservation::
          kRawLidarExtracted);
  testing::enterLifecycleBlock(
      testing::LifecycleBlockPoint::kRawLidarExtracted);
#endif
  lock.lock();
  if (worker_cancel_requested_) {
    lock.unlock();
#ifdef FAST_LIO_CORE_TESTING
    testing::recordWorkerObservation(
        testing::CoreWorkerObservation::
            kRawLidarCanceled);
#endif
    return false;
  }
  lock.unlock();

#ifdef FAST_LIO_CORE_TESTING
  testing::recordWorkerObservation(
      testing::CoreWorkerObservation::
          kPreprocessingStarted);
  testing::enterLifecycleBlock(
      testing::LifecycleBlockPoint::kPreprocessing);
#endif
  std::optional<FrontendPreprocessingResult>
      preprocessing_result;
  try {
    preprocessing_result.emplace(
        preprocessing_session->preprocess(
            std::move(task)));
  } catch (...) {
    lock.lock();
    latchTerminalLocked(
        TerminalFaultReason::kInternalInvariant);
    lock.unlock();
    return true;
  }
#ifdef FAST_LIO_CORE_TESTING
  testing::recordWorkerObservation(
      testing::CoreWorkerObservation::
          kPreprocessingCompleted);
#endif

  lock.lock();
  if (worker_cancel_requested_) {
    lock.unlock();
    return false;
  }
  const bool session_matches =
      state_.session_id == preprocessing_session_id &&
      session_.get() == preprocessing_session &&
      !session_transition_pending_.has_value();
  const FrontendPreprocessingCommitStatus commit_status =
      session_matches
          ? session_->commitPreprocessing(
                std::move(*preprocessing_result))
          : FrontendPreprocessingCommitStatus::kDiscarded;
  lock.unlock();
#ifdef FAST_LIO_CORE_TESTING
  if (commit_status ==
      FrontendPreprocessingCommitStatus::kDiscarded) {
    testing::recordWorkerObservation(
        testing::CoreWorkerObservation::
            kPreprocessingCommitDiscarded);
  }
#else
  (void)commit_status;
#endif
  preprocessing_result.reset();
  return true;
}

// Anchors or maps one group and returns with the runtime lock released.
bool FastLioCore::Impl::processReadyMeasurement(
    std::unique_lock<std::mutex>& lock,
    MeasurementResult&& measurement) {
  const double preprocessing_seconds =
      measurement.preprocessing_duration_seconds.value_or(0.0);
  MeasurementGroup group =
      std::move(*measurement.measurement);
  lock.unlock();
#ifdef FAST_LIO_CORE_TESTING
  testing::recordWorkerObservation(
      testing::CoreWorkerObservation::kReadyGroup);
  testing::enterLifecycleBlock(
      testing::LifecycleBlockPoint::kGroupReadyBeforeMapping);
#endif
  lock.lock();
  if (worker_cancel_requested_) {
    lock.unlock();
#ifdef FAST_LIO_CORE_TESTING
    testing::recordWorkerObservation(
        testing::CoreWorkerObservation::
            kGroupCanceledBeforeMapping);
#endif
    return false;
  }
  if (session_transition_pending_.has_value()) {
    lock.unlock();
    return true;
  }
  if (!session_->hasFirstLidarTime()) {
    session_->anchorFirstLidarTime(
        group.lidar_begin_time_seconds);
    lock.unlock();
#ifdef FAST_LIO_CORE_TESTING
    testing::recordWorkerObservation(
        testing::CoreWorkerObservation::kAnchoredGroup);
#endif
    return true;
  }

  detail::ResultPool* const mapping_pool =
      result_pool_.get();
  const std::uint64_t mapping_session_id =
      *state_.session_id;
  lock.unlock();
  FrameResultLease result_lease =
      mapping_pool->tryAcquire();
  MappingOutputRequest output_request;
  if (result_lease) {
    output_request =
        mapping_pool->mappingOutputRequest(result_lease);
  }

#ifdef FAST_LIO_CORE_TESTING
  testing::recordWorkerObservation(
      testing::CoreWorkerObservation::kMappingStarted);
  testing::enterLifecycleBlock(
      testing::LifecycleBlockPoint::kMapping);
#endif
  MappingResult mapping_result;
  try {
#ifdef FAST_LIO_CORE_TESTING
    if (testing::consumeWorkerFailure(
            testing::WorkerFailurePoint::
                kMappingPreflightInvalidInput)) {
      group.lidar.reset();
    }
    if (testing::consumeWorkerFailure(
            testing::WorkerFailurePoint::kLateMapCommit)) {
#ifdef FAST_LIO_MAPPING_ENGINE_TESTING
      session_->failNextMapCommitForTest();
#else
      throw std::logic_error(
          "late map fault requires testable mapping");
#endif
    }
    if (testing::consumeWorkerFailure(
            testing::WorkerFailurePoint::kMapCapacity)) {
#ifdef FAST_LIO_MAPPING_ENGINE_TESTING
      session_->failNextMapCapacityForTest();
#else
      throw std::logic_error(
          "map-capacity fault requires testable mapping");
#endif
    }
    if (testing::consumeWorkerFailure(
            testing::WorkerFailurePoint::
                kInternalInvariant)) {
      throw std::logic_error(
          "test-injected runtime invariant");
    }
#endif
    mapping_result = session_->process(
        group, output_request);
  } catch (...) {
    lock.lock();
    latchTerminalLocked(
        TerminalFaultReason::kInternalInvariant);
    lock.unlock();
    return true;
  }
#ifdef FAST_LIO_CORE_TESTING
  testing::recordWorkerObservation(
      testing::CoreWorkerObservation::kMappingCompleted);
#endif

  lock.lock();
  if (worker_cancel_requested_) {
    lock.unlock();
    return false;
  }
  state_.map_memory = publicMapMemoryStatistics(
      mapping_result.statistics.map_memory);
  if (mapping_result.status ==
      MappingProcessStatus::kFault) {
    latchTerminalLocked(
        terminalReason(mapping_result.fault));
    lock.unlock();
    return true;
  }
  if (session_transition_pending_.has_value()) {
    lock.unlock();
    return true;
  }
  if (mapping_result.initialization_completed &&
      !queueControlEventLocked(
          ImuInitializationCompleted{
              mapping_session_id,
              group.lidar_end_time_seconds})) {
    latchTerminalLocked(
        TerminalFaultReason::kInternalInvariant,
        false);
    lock.unlock();
    return true;
  }
  if (!mapping_result.output_eligible) {
    lock.unlock();
    return true;
  }
  if (!result_lease) {
    ++state_.outputs.pool_exhausted_frame_results;
    lock.unlock();
    return true;
  }

  lock.unlock();
  try {
    mapping_pool->materialize(
        result_lease,
        mapping_session_id,
        preprocessing_seconds,
        mapping_result);
  } catch (...) {
    lock.lock();
    latchTerminalLocked(
        TerminalFaultReason::kInternalInvariant);
    lock.unlock();
    return true;
  }
  lock.lock();
  if (worker_cancel_requested_) {
    lock.unlock();
    return false;
  }
  if (session_transition_pending_.has_value()) {
    lock.unlock();
    return true;
  }
  (void)deliverFrameResult(lock, result_lease);
  lock.unlock();
  return true;
}

// Delivers committed events and serially drains transition/frontend work.
void FastLioCore::Impl::workerMain() noexcept {
  std::unique_lock<std::mutex> lock(mutex_);
  worker_condition_.wait(
      lock,
      [this] {
        return worker_gate_open_ || worker_cancel_requested_;
      });
  if (worker_cancel_requested_ && !worker_gate_open_) {
    return;
  }

  while (true) {
    if (!pending_control_events_.empty()) {
      if (!deliverPendingControlEvents(lock) ||
          worker_cancel_requested_ ||
          state_.lifecycle == CoreLifecycle::kTerminal) {
        return;
      }
      continue;
    }
    if (worker_cancel_requested_) {
      return;
    }
    if (session_transition_pending_.has_value()) {
      if (!processPendingSessionTransition(lock)) {
        return;
      }
      continue;
    }

    std::optional<FrontendPreprocessingTask> preprocessing_task =
        session_->preparePreprocessing();
    if (preprocessing_task.has_value()) {
      if (!processPreprocessingTask(
              lock, std::move(*preprocessing_task))) {
        return;
      }
      lock.lock();
      continue;
    }

    MeasurementResult measurement =
        session_->tryGetReadyMeasurement();
    if (measurement.status == MeasurementStatus::kReady) {
      if (!processReadyMeasurement(
              lock, std::move(measurement))) {
        return;
      }
      lock.lock();
      continue;
    }

    const std::uint64_t observed_input_generation =
        input_generation_;
#ifdef FAST_LIO_CORE_TESTING
    lock.unlock();
    testing::recordWorkerIdleWait();
    lock.lock();
#endif
    worker_condition_.wait(
        lock,
        [this, observed_input_generation] {
          return worker_cancel_requested_ ||
              !pending_control_events_.empty() ||
              session_transition_pending_.has_value() ||
              input_generation_ != observed_input_generation;
        });
  }
}

}  // namespace core
}  // namespace fast_lio
