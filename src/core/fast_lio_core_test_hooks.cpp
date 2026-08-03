#include "fast_lio_core_test_hooks.hpp"

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <cstdlib>
#include <mutex>
#include <stdexcept>

namespace fast_lio {
namespace core {
namespace testing {
namespace {

/**
 * Process-local deterministic controls used only by the testable core target.
 */
struct CoreTestHooks {
  std::mutex mutex;
  std::condition_variable condition;
  bool failure_armed = false;
  StartupFailurePoint failure = StartupFailurePoint::kSessionConstruction;
  bool worker_failure_armed = false;
  WorkerFailurePoint worker_failure =
      WorkerFailurePoint::kMappingPreflightInvalidInput;
  bool block_armed = false;
  LifecycleBlockPoint block = LifecycleBlockPoint::kSessionConstruction;
  bool block_entered = false;
  bool block_released = false;
  std::uint64_t idle_wait_count = 0;
  bool old_session_release_pending = false;
  std::chrono::steady_clock::time_point old_session_release_started;
  CoreWorkerTestSnapshot worker;
};

CoreTestHooks hooks;
constexpr auto kHookTimeout = std::chrono::seconds(5);

// Returns the selected mutable counter within test-owned hook storage.
std::uint64_t& observationCounter(
    CoreWorkerObservation observation) {
  switch (observation) {
    case CoreWorkerObservation::kRawLidarExtracted:
      return hooks.worker.raw_lidar_extracted;
    case CoreWorkerObservation::kRawLidarCanceled:
      return hooks.worker.raw_lidar_canceled;
    case CoreWorkerObservation::kPreprocessingStarted:
      return hooks.worker.preprocessing_started;
    case CoreWorkerObservation::kPreprocessingCompleted:
      return hooks.worker.preprocessing_completed;
    case CoreWorkerObservation::kPreprocessingCommitDiscarded:
      return hooks.worker.preprocessing_commit_discarded;
    case CoreWorkerObservation::kReadyGroup:
      return hooks.worker.ready_groups;
    case CoreWorkerObservation::kAnchoredGroup:
      return hooks.worker.anchored_groups;
    case CoreWorkerObservation::kGroupCanceledBeforeMapping:
      return hooks.worker.groups_canceled_before_mapping;
    case CoreWorkerObservation::kMappingStarted:
      return hooks.worker.mapping_started;
    case CoreWorkerObservation::kMappingCompleted:
      return hooks.worker.mapping_completed;
    case CoreWorkerObservation::kSessionReplacementStarted:
      return hooks.worker.session_replacements_started;
    case CoreWorkerObservation::kSessionReplacementCommitted:
      return hooks.worker.session_replacements_committed;
    case CoreWorkerObservation::kSameIdSessionRebuild:
      return hooks.worker.same_id_session_rebuilds;
    case CoreWorkerObservation::kLidarBootstrapApplied:
      return hooks.worker.lidar_bootstraps_applied;
    case CoreWorkerObservation::kImuBootstrapApplied:
      return hooks.worker.imu_bootstraps_applied;
    case CoreWorkerObservation::kSelfSyncBootstrapApplied:
      return hooks.worker.self_sync_bootstraps_applied;
  }
  std::abort();
}

}  // namespace

// Consumes and returns whether one selected resource failure is armed.
bool consumeStartupFailure(StartupFailurePoint point) {
  std::lock_guard<std::mutex> lock(hooks.mutex);
  if (!hooks.failure_armed || hooks.failure != point) {
    return false;
  }
  hooks.failure_armed = false;
  return true;
}

// Consumes and returns whether one selected worker fault is armed.
bool consumeWorkerFailure(WorkerFailurePoint point) {
  std::lock_guard<std::mutex> lock(hooks.mutex);
  if (!hooks.worker_failure_armed ||
      hooks.worker_failure != point) {
    return false;
  }
  hooks.worker_failure_armed = false;
  return true;
}

// Blocks one selected lifecycle boundary until its test releases it.
void enterLifecycleBlock(LifecycleBlockPoint point) {
  std::unique_lock<std::mutex> lock(hooks.mutex);
  if (!hooks.block_armed || hooks.block != point) {
    return;
  }
  hooks.block_entered = true;
  hooks.condition.notify_all();
  if (!hooks.condition.wait_until(
          lock,
          std::chrono::system_clock::now() + kHookTimeout,
          [] { return hooks.block_released; })) {
    std::terminate();
  }
  hooks.block_armed = false;
}

// Records that the worker reached its condition-variable idle wait.
void recordWorkerIdleWait() {
  std::lock_guard<std::mutex> lock(hooks.mutex);
  ++hooks.idle_wait_count;
  hooks.condition.notify_all();
}

// Increments one selected worker observation atomically.
void recordWorkerObservation(
    CoreWorkerObservation observation) {
  std::lock_guard<std::mutex> lock(hooks.mutex);
  ++observationCounter(observation);
  hooks.condition.notify_all();
}

// Accounts one owner as soon as its lifetime probe has been constructed.
void recordSessionOwnerConstructed() {
  std::lock_guard<std::mutex> lock(hooks.mutex);
  ++hooks.worker.session_owners_constructed;
  ++hooks.worker.live_session_owners;
  hooks.worker.maximum_session_owners = std::max(
      hooks.worker.maximum_session_owners,
      hooks.worker.live_session_owners);
  hooks.condition.notify_all();
}

// Accounts final release after every later-declared session member is gone.
void recordSessionOwnerDestroyed() {
  const auto released = std::chrono::steady_clock::now();
  std::lock_guard<std::mutex> lock(hooks.mutex);
  ++hooks.worker.session_owners_destroyed;
  if (hooks.worker.live_session_owners > 0U) {
    --hooks.worker.live_session_owners;
  }
  if (hooks.old_session_release_pending) {
    const auto duration = std::chrono::duration_cast<
        std::chrono::microseconds>(
        released - hooks.old_session_release_started);
    hooks.worker.maximum_old_session_release_microseconds = std::max(
        hooks.worker.maximum_old_session_release_microseconds,
        static_cast<std::uint64_t>(duration.count()));
    hooks.old_session_release_pending = false;
  }
  hooks.condition.notify_all();
}

// Captures the instant immediately before the worker resets its old owner.
void beginOldSessionReleaseMeasurement() {
  std::lock_guard<std::mutex> lock(hooks.mutex);
  hooks.old_session_release_pending = true;
  hooks.old_session_release_started =
      std::chrono::steady_clock::now();
}

// Clears every pending failure, block, and observation in the testable core.
void resetCoreTestHooks() {
  std::lock_guard<std::mutex> lock(hooks.mutex);
  hooks.failure_armed = false;
  hooks.worker_failure_armed = false;
  hooks.block_armed = false;
  hooks.block_entered = false;
  hooks.block_released = false;
  hooks.idle_wait_count = 0;
  hooks.old_session_release_pending = false;
  hooks.worker = {};
}

// Makes the next resource construction fail once at the selected boundary.
void failNextStartupAt(StartupFailurePoint point) {
  std::lock_guard<std::mutex> lock(hooks.mutex);
  hooks.failure = point;
  hooks.failure_armed = true;
}

// Makes the next eligible worker stage fail once at the selected boundary.
void failNextWorkerAt(WorkerFailurePoint point) {
  std::lock_guard<std::mutex> lock(hooks.mutex);
  hooks.worker_failure = point;
  hooks.worker_failure_armed = true;
}

// Arms one lifecycle boundary to stop until releaseCoreTestBlock() is called.
void blockNextLifecyclePoint(LifecycleBlockPoint point) {
  std::lock_guard<std::mutex> lock(hooks.mutex);
  hooks.block = point;
  hooks.block_armed = true;
  hooks.block_entered = false;
  hooks.block_released = false;
}

// Waits with a bounded timeout until the armed boundary has been reached.
void waitForCoreTestBlock() {
  std::unique_lock<std::mutex> lock(hooks.mutex);
  if (!hooks.condition.wait_until(
          lock,
          std::chrono::system_clock::now() + kHookTimeout,
          [] { return hooks.block_entered; })) {
    throw std::runtime_error("lifecycle test block timed out");
  }
}

// Releases the currently reached lifecycle boundary.
void releaseCoreTestBlock() {
  std::lock_guard<std::mutex> lock(hooks.mutex);
  hooks.block_released = true;
  hooks.condition.notify_all();
}

// Waits until the worker enters its condition-variable idle wait.
void waitForWorkerIdle() {
  std::unique_lock<std::mutex> lock(hooks.mutex);
  if (!hooks.condition.wait_until(
          lock,
          std::chrono::system_clock::now() + kHookTimeout,
          [] { return hooks.idle_wait_count > 0; })) {
    throw std::runtime_error("worker idle wait timed out");
  }
}

// Returns how many times the worker entered its idle condition wait.
std::uint64_t workerIdleWaitCount() {
  std::lock_guard<std::mutex> lock(hooks.mutex);
  return hooks.idle_wait_count;
}

// Returns copied worker-stage counters from the testable core.
CoreWorkerTestSnapshot coreWorkerTestSnapshot() {
  std::lock_guard<std::mutex> lock(hooks.mutex);
  return hooks.worker;
}

}  // namespace testing
}  // namespace core
}  // namespace fast_lio
