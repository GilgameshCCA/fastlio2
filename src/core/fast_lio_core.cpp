#include "fast_lio_core_impl.hpp"

#include "fast_lio_config_validation.hpp"

#include <new>
#include <stdexcept>
#include <utility>

namespace fast_lio {
namespace core {
namespace {

// Maps one frontend continuity classification to its public event reason.
SessionInterruptionReason sessionInterruptionReason(
    FrontendContinuityCause cause) noexcept {
  switch (cause) {
    case FrontendContinuityCause::kInputRejected:
      return SessionInterruptionReason::kInputRejected;
    case FrontendContinuityCause::kLidarRawTimeRollback:
      return SessionInterruptionReason::kLidarRawTimeRollback;
    case FrontendContinuityCause::kImuRawTimeRollback:
      return SessionInterruptionReason::kImuRawTimeRollback;
    case FrontendContinuityCause::kImuRawTimeGap:
      return SessionInterruptionReason::kImuRawTimeGap;
    case FrontendContinuityCause::kLidarCapacity:
      return SessionInterruptionReason::kLidarCapacity;
    case FrontendContinuityCause::kImuCapacity:
      return SessionInterruptionReason::kImuCapacity;
    case FrontendContinuityCause::kLidarEviction:
      return SessionInterruptionReason::kLidarEviction;
    case FrontendContinuityCause::kSelfSyncEstablished:
      return SessionInterruptionReason::kSelfSyncEstablished;
    case FrontendContinuityCause::kNone:
      return SessionInterruptionReason::kInputRejected;
  }
  return SessionInterruptionReason::kInputRejected;
}

}  // namespace

// Copies construction config without creating a session or worker thread.
FastLioCore::Impl::Impl(FastLioCoreConfig config)
    : config_(std::move(config)) {
  pending_control_events_.reserve(
      kMaximumPendingControlEvents);
}

// Registers the one result callback while the lifecycle remains Created.
bool FastLioCore::Impl::setResultCallback(ResultCallback callback) {
  if (!callback) {
    return false;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (state_.lifecycle != CoreLifecycle::kCreated) {
    return false;
  }
  result_callback_ = std::move(callback);
  return true;
}

// Registers the one event callback while the lifecycle remains Created.
bool FastLioCore::Impl::setEventCallback(EventCallback callback) {
  if (!callback) {
    return false;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (state_.lifecycle != CoreLifecycle::kCreated) {
    return false;
  }
  event_callback_ = std::move(callback);
  return true;
}

// Performs the candidate-session/thread transaction and commits session 1.
StartResult FastLioCore::Impl::start() {
  bool startup_committed = false;
  bool startup_event_failed = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (state_.lifecycle != CoreLifecycle::kCreated ||
        !result_callback_ ||
        !event_callback_) {
      return {
          StartStatus::kRejected,
          state_.lifecycle,
          state_.session_id};
    }
    state_.lifecycle = CoreLifecycle::kStarting;
    startup_active_ = true;
    startup_cancel_requested_ = false;
    worker_gate_open_ = false;
    worker_cancel_requested_ = false;
  }

#ifdef FAST_LIO_CORE_TESTING
  testing::enterLifecycleBlock(
      testing::LifecycleBlockPoint::kResultPoolConstruction);
#endif
  if (startupWasCanceled()) {
    return finishCanceledStartup();
  }

  std::unique_ptr<detail::ResultPool> candidate_pool;
  try {
#ifdef FAST_LIO_CORE_TESTING
    if (testing::consumeStartupFailure(
            testing::StartupFailurePoint::
                kResultPoolConstruction)) {
      throw std::bad_alloc();
    }
#endif
    candidate_pool =
        std::make_unique<detail::ResultPool>(config_);
  } catch (...) {
    return finishFailedStartup();
  }

  if (startupWasCanceled()) {
    candidate_pool.reset();
    return finishCanceledStartup();
  }

#ifdef FAST_LIO_CORE_TESTING
  testing::enterLifecycleBlock(
      testing::LifecycleBlockPoint::kSessionConstruction);
#endif
  if (startupWasCanceled()) {
    candidate_pool.reset();
    return finishCanceledStartup();
  }

  std::unique_ptr<EstimationSession> candidate_session;
  MapMemoryStatistics candidate_map_memory;
  try {
#ifdef FAST_LIO_CORE_TESTING
    if (testing::consumeStartupFailure(
            testing::StartupFailurePoint::kSessionConstruction)) {
      throw std::bad_alloc();
    }
#endif
    candidate_session =
        std::make_unique<EstimationSession>(config_);
    candidate_map_memory = publicMapMemoryStatistics(
        candidate_session->mapMemoryStatistics());
  } catch (...) {
    candidate_pool.reset();
    return finishFailedStartup();
  }

  if (startupWasCanceled()) {
    candidate_session.reset();
    candidate_pool.reset();
    return finishCanceledStartup();
  }

  std::thread candidate_worker;
  try {
#ifdef FAST_LIO_CORE_TESTING
    if (testing::consumeStartupFailure(
            testing::StartupFailurePoint::kThreadCreation)) {
      throw std::bad_alloc();
    }
#endif
    candidate_worker = std::thread(&Impl::workerMain, this);
  } catch (...) {
    candidate_session.reset();
    candidate_pool.reset();
    return finishFailedStartup();
  }

  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (startup_cancel_requested_ ||
        state_.lifecycle == CoreLifecycle::kStopping) {
      worker_cancel_requested_ = true;
      worker_condition_.notify_all();
    } else if (!queueControlEventLocked(
                   SessionStarted{std::uint64_t{1}})) {
      worker_cancel_requested_ = true;
      worker_condition_.notify_all();
      startup_event_failed = true;
    } else {
      result_pool_ = std::move(candidate_pool);
      session_ = std::move(candidate_session);
      worker_ = std::move(candidate_worker);
      initial_event_hook_pending_ = true;
      state_.lifecycle = CoreLifecycle::kRunning;
      state_.session_id = 1;
      state_.map_memory = candidate_map_memory;
      worker_gate_open_ = true;
      startup_active_ = false;
      worker_condition_.notify_all();
      lifecycle_condition_.notify_all();
      startup_committed = true;
    }
  }

  if (startup_committed) {
#ifdef FAST_LIO_CORE_TESTING
    testing::enterLifecycleBlock(
        testing::LifecycleBlockPoint::
            kAfterStartupCommitBeforeReturn);
#endif
    return {
        StartStatus::kSuccess,
        CoreLifecycle::kRunning,
        std::uint64_t{1}};
  }

  candidate_worker.join();
  candidate_session.reset();
  candidate_pool.reset();
  return startup_event_failed
      ? finishFailedStartup()
      : finishCanceledStartup();
}

// Permanently stops startup or the committed worker and destroys its session.
void FastLioCore::Impl::stop() noexcept {
  bool join_worker = false;
  {
    std::unique_lock<std::mutex> lock(mutex_);
    switch (state_.lifecycle) {
      case CoreLifecycle::kCreated:
        state_.lifecycle = CoreLifecycle::kStopped;
        lifecycle_condition_.notify_all();
        return;
      case CoreLifecycle::kStarting:
        state_.lifecycle = CoreLifecycle::kStopping;
        startup_cancel_requested_ = true;
        worker_cancel_requested_ = true;
        worker_condition_.notify_all();
        lifecycle_condition_.wait(
            lock,
            [this] {
              return !startup_active_ &&
                  state_.lifecycle == CoreLifecycle::kStopped;
            });
        return;
      case CoreLifecycle::kRunning:
      case CoreLifecycle::kTerminal:
        state_.lifecycle = CoreLifecycle::kStopping;
        worker_cancel_requested_ = true;
        worker_condition_.notify_all();
        if (!join_in_progress_) {
          join_in_progress_ = true;
          join_worker = true;
        }
        break;
      case CoreLifecycle::kStopping:
        lifecycle_condition_.wait(
            lock,
            [this] {
              return state_.lifecycle == CoreLifecycle::kStopped;
            });
        return;
      case CoreLifecycle::kStopped:
        return;
    }
  }

  if (join_worker && worker_.joinable()) {
    worker_.join();
  }

  std::unique_ptr<EstimationSession> stopped_session;
  std::unique_ptr<detail::ResultPool> stopped_pool;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stopped_session = std::move(session_);
    stopped_pool = std::move(result_pool_);
  }
  stopped_session.reset();
  stopped_pool.reset();

  {
    std::lock_guard<std::mutex> lock(mutex_);
    join_in_progress_ = false;
    state_.lifecycle = CoreLifecycle::kStopped;
    state_.map_memory = {};
    lifecycle_condition_.notify_all();
  }
}

// Validates and transfers one LiDAR frame under the short runtime lock.
InputResult FastLioCore::Impl::pushLidar(Mid360Frame&& frame) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (state_.lifecycle != CoreLifecycle::kRunning ||
      session_ == nullptr) {
    return inputResultLocked(false);
  }
  if (session_transition_pending_.has_value() ||
      session_transition_active_) {
    return transitioningInputResultLocked();
  }

  const bool anchored = session_->hasFirstLidarTime();
  const PushResult result =
      session_->pushLidar(std::move(frame));
  FrontendContinuityTransition transition;
  if (anchored) {
    // Capacity rejection is the only branch that consumes rejected_input, and
    // that frontend branch deliberately leaves frame unmoved.
    transition = session_->extractLidarTransition(
        std::move(frame));
  }
  const bool capacity_bootstrap =
      transition.cause ==
      FrontendContinuityCause::kLidarCapacity;
  const bool accepted =
      capacity_bootstrap ||
      result.status != PushStatus::kRejected;
  if (accepted) {
    ++state_.inputs.accepted_lidar_frames;
    const std::uint64_t prior_evictions =
        session_->observedEvictedLidarFrames();
    state_.inputs.evicted_lidar_frames +=
        result.counters.evicted_lidar_frames -
        prior_evictions;
    session_->setObservedEvictedLidarFrames(
        result.counters.evicted_lidar_frames);
    notifyWorkerOfInputLocked();
  } else {
    ++state_.inputs.rejected_lidar_frames;
  }
  if (anchored &&
      transition.cause != FrontendContinuityCause::kNone) {
    scheduleSessionTransitionLocked(
        true,
        sessionInterruptionReason(transition.cause),
        std::move(transition.bootstrap));
  }
  return inputResultLocked(accepted);
}

// Validates and copies one IMU sample under the short runtime lock.
InputResult FastLioCore::Impl::pushImu(ImuSample sample) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (state_.lifecycle != CoreLifecycle::kRunning ||
      session_ == nullptr) {
    return inputResultLocked(false);
  }
  if (session_transition_pending_.has_value() ||
      session_transition_active_) {
    return transitioningInputResultLocked();
  }

  const bool anchored = session_->hasFirstLidarTime();
  const PushResult result =
      session_->pushImu(std::move(sample));
  FrontendContinuityTransition transition;
  if (anchored) {
    transition = session_->extractImuTransition();
  }
  const bool accepted =
      result.status != PushStatus::kRejected;
  if (accepted) {
    ++state_.inputs.accepted_imu_samples;
    notifyWorkerOfInputLocked();
  } else {
    ++state_.inputs.rejected_imu_samples;
  }
  if (anchored &&
      transition.cause != FrontendContinuityCause::kNone) {
    scheduleSessionTransitionLocked(
        true,
        sessionInterruptionReason(transition.cause),
        std::move(transition.bootstrap));
  }
  return inputResultLocked(accepted);
}

// Records one adapter discontinuity without reaching into either submodule.
InputResult FastLioCore::Impl::notifyInputDiscontinuity(
    InputDiscontinuityReason) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (state_.lifecycle != CoreLifecycle::kRunning ||
      session_ == nullptr) {
    return inputResultLocked(false);
  }
  if (session_transition_pending_.has_value() ||
      session_transition_active_) {
    return transitioningInputResultLocked();
  }
  const bool anchored = session_->hasFirstLidarTime();
  ++state_.inputs.input_discontinuities;
  scheduleSessionTransitionLocked(
      anchored,
      SessionInterruptionReason::kExternalInputLoss,
      std::nullopt);
  return inputResultLocked(true);
}

// Copies the complete small public state while holding only the runtime lock.
CoreState FastLioCore::Impl::state() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return state_;
}

#ifdef FAST_LIO_CORE_TESTING
// Acquires one ordinary lease from the committed fixed pool for tests.
FrameResultLease FastLioCore::Impl::acquireResultLeaseForTest() {
  std::lock_guard<std::mutex> lock(mutex_);
  return result_pool_ == nullptr
      ? FrameResultLease{}
      : result_pool_->tryAcquire();
}

// Copies committed fixed-pool observations for tests.
std::optional<testing::ResultPoolTestSnapshot>
FastLioCore::Impl::resultPoolSnapshotForTest() const {
  std::lock_guard<std::mutex> lock(mutex_);
  if (result_pool_ == nullptr) {
    return std::nullopt;
  }
  return testing::ResultPoolTestAccess::snapshot(
      *result_pool_);
}

// Serializes stop while rebuilding the idle committed test session.
void FastLioCore::Impl::rebuildCurrentMapForTest(
    const std::size_t point_count) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (state_.lifecycle != CoreLifecycle::kRunning ||
      session_ == nullptr ||
      session_transition_pending_.has_value() ||
      session_transition_active_) {
    throw std::runtime_error(
        "test map rebuild requires one idle committed session");
  }
  session_->rebuildMapForTest(point_count);
  const MapMemoryStatistics memory = publicMapMemoryStatistics(
      session_->mapMemoryStatistics());
  state_.map_memory = memory;
}
#endif

// Returns whether a concurrent stop canceled the startup transaction.
bool FastLioCore::Impl::startupWasCanceled() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return startup_cancel_requested_ ||
      state_.lifecycle == CoreLifecycle::kStopping;
}

// Returns Created/resource-failure or Stopped/canceled after a thrown resource.
StartResult FastLioCore::Impl::finishFailedStartup() {
  std::lock_guard<std::mutex> lock(mutex_);
  const bool canceled =
      startup_cancel_requested_ ||
      state_.lifecycle == CoreLifecycle::kStopping;
  startup_active_ = false;
  state_.lifecycle =
      canceled ? CoreLifecycle::kStopped : CoreLifecycle::kCreated;
  lifecycle_condition_.notify_all();
  return {
      canceled ? StartStatus::kCanceled : StartStatus::kResourceFailure,
      state_.lifecycle,
      state_.session_id};
}

// Completes a stop-owned startup cancellation after candidate cleanup.
StartResult FastLioCore::Impl::finishCanceledStartup() {
  std::lock_guard<std::mutex> lock(mutex_);
  startup_active_ = false;
  state_.lifecycle = CoreLifecycle::kStopped;
  lifecycle_condition_.notify_all();
  return {
      StartStatus::kCanceled,
      CoreLifecycle::kStopped,
      state_.session_id};
}

// Advances the explicit worker predicate after one accepted input operation.
void FastLioCore::Impl::notifyWorkerOfInputLocked() {
  ++input_generation_;
  worker_condition_.notify_all();
}

// Queues one cold-session construction and excludes later input immediately.
void FastLioCore::Impl::scheduleSessionTransitionLocked(
    bool increments_session_id,
    SessionInterruptionReason reason,
    std::optional<FrontendSessionBootstrap> bootstrap) {
  session_transition_pending_.emplace(
      PendingSessionTransition{
          increments_session_id,
          reason,
          std::move(bootstrap)});
  notifyWorkerOfInputLocked();
}

// Returns the dedicated disposition used while a candidate is outstanding.
InputResult
FastLioCore::Impl::transitioningInputResultLocked() const {
  return {
      InputStatus::kTransitioning,
      state_.session_id,
      state_.inputs};
}

// Maps the current lifecycle to one input result without running a module.
InputResult FastLioCore::Impl::inputResultLocked(
    bool accepted) const {
  InputStatus status = InputStatus::kRejected;
  switch (state_.lifecycle) {
    case CoreLifecycle::kCreated:
      status = InputStatus::kNotRunning;
      break;
    case CoreLifecycle::kStarting:
      status = InputStatus::kTransitioning;
      break;
    case CoreLifecycle::kRunning:
      status = accepted
          ? InputStatus::kAccepted
          : InputStatus::kRejected;
      break;
    case CoreLifecycle::kTerminal:
      status = InputStatus::kTerminal;
      break;
    case CoreLifecycle::kStopping:
    case CoreLifecycle::kStopped:
      status = InputStatus::kStopped;
      break;
  }
  return {status, state_.session_id, state_.inputs};
}

// Validates and copies config, leaving a Created object with no session.
FastLioCore::FastLioCore(FastLioCoreConfig config)
    : impl_(nullptr) {
  detail::validateFastLioCoreConfig(config);
  impl_ = std::make_unique<Impl>(std::move(config));
}

// Stops and joins a started instance before releasing hidden state.
FastLioCore::~FastLioCore() {
  impl_->stop();
}

// Registers the sole result callback; succeeds only while Created.
bool FastLioCore::setResultCallback(ResultCallback callback) {
  return impl_->setResultCallback(std::move(callback));
}

// Registers the sole control-event callback; succeeds only while Created.
bool FastLioCore::setEventCallback(EventCallback callback) {
  return impl_->setEventCallback(std::move(callback));
}

// Attempts the one startup transaction without waiting for input.
StartResult FastLioCore::start() {
  return impl_->start();
}

// Permanently stops this instance and joins its worker; repeated calls succeed.
void FastLioCore::stop() noexcept {
  impl_->stop();
}

// Transfers one Mid-360 frame into the active session input boundary.
InputResult FastLioCore::pushLidar(Mid360Frame&& frame) {
  return impl_->pushLidar(std::move(frame));
}

// Copies one small native-unit IMU value into the active session boundary.
InputResult FastLioCore::pushImu(ImuSample sample) {
  return impl_->pushImu(std::move(sample));
}

// Reports adapter-side loss; it cannot inject or splice estimation state.
InputResult FastLioCore::notifyInputDiscontinuity(
    InputDiscontinuityReason reason) {
  return impl_->notifyInputDiscontinuity(reason);
}

// Copies the current lifecycle, session, counters, and terminal status.
CoreState FastLioCore::state() const {
  return impl_->state();
}

#ifdef FAST_LIO_CORE_TESTING
// Acquires one ordinary lease from the committed pool, or returns empty.
FrameResultLease testing::FastLioCoreTestAccess::acquireResultLease(
    FastLioCore& core) {
  return core.impl_->acquireResultLeaseForTest();
}

// Copies pool observations, or returns no value before/after pool ownership.
std::optional<testing::ResultPoolTestSnapshot>
testing::FastLioCoreTestAccess::resultPoolSnapshot(
    const FastLioCore& core) {
  return core.impl_->resultPoolSnapshotForTest();
}

// Rebuilds the private test-session map without exposing its implementation.
void testing::FastLioCoreTestAccess::rebuildCurrentMap(
    FastLioCore& core,
    const std::size_t point_count) {
  core.impl_->rebuildCurrentMapForTest(point_count);
}
#endif

}  // namespace core
}  // namespace fast_lio
