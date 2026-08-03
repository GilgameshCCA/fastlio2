#ifndef FAST_LIO_CORE_FAST_LIO_CORE_IMPL_HPP
#define FAST_LIO_CORE_FAST_LIO_CORE_IMPL_HPP

#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <thread>
#include <vector>

#include "estimation_session.hpp"
#include "fast_lio/core/fast_lio_core.hpp"
#include "result_pool.hpp"

#ifdef FAST_LIO_CORE_TESTING
#include "fast_lio_core_test_hooks.hpp"
#endif

namespace fast_lio {
namespace core {

// Converts source-only mapping counters into the installed read-only value.
inline MapMemoryStatistics publicMapMemoryStatistics(
    const MappingMemoryStatistics& source) noexcept {
  MapMemoryStatistics result;
  result.published_nodes = source.published_nodes;
  result.rebuild_candidate_nodes = source.rebuild_candidate_nodes;
  result.detached_old_pending_delete_nodes =
      source.detached_old_pending_delete_nodes;
  result.live_nodes = source.live_nodes;
  result.live_nodes_high_water = source.live_nodes_high_water;
  result.live_nodes_limit = source.live_nodes_limit;
  result.rebuild_log_operations = source.rebuild_log_operations;
  result.rebuild_log_operations_high_water =
      source.rebuild_log_operations_high_water;
  result.rebuild_log_operations_limit =
      source.rebuild_log_operations_limit;
  return result;
}

/**
 * Hidden single-owner runtime implementation shared by its two source units.
 *
 * Contract:
 * - fast_lio_core.cpp owns lifecycle, public input, and facade operations.
 * - fast_lio_core_worker.cpp owns event delivery, cold-session replacement,
 *   and the serialized preprocessing/mapping loop.
 * - mutex_ protects lifecycle, callbacks, startup ownership, counters, the
 *   committed session pointer, and every worker predicate.
 * - No module lock, callback, MappingEngine call, session destruction, ROS
 *   operation, or I/O occurs while mutex_ is held.
 *
 * This source-tree-only definition is not installed. Other modules must use
 * FastLioCore's public value interface and must not include this header,
 * inspect its state, or call worker operations directly.
 */
#if defined(__GNUC__) || defined(__clang__)
class __attribute__((visibility("hidden"))) FastLioCore::Impl {
#else
class FastLioCore::Impl {
#endif
 public:
  // Copies construction config without creating a session or worker thread.
  explicit Impl(FastLioCoreConfig config);

  // Registers the one result callback while the lifecycle remains Created.
  bool setResultCallback(ResultCallback callback);

  // Registers the one event callback while the lifecycle remains Created.
  bool setEventCallback(EventCallback callback);

  // Performs the candidate-session/thread transaction and commits session 1.
  StartResult start();

  // Permanently stops startup or the committed worker and destroys its session.
  void stop() noexcept;

  // Validates and transfers one LiDAR frame under the short runtime lock.
  InputResult pushLidar(Mid360Frame&& frame);

  // Validates and copies one IMU sample under the short runtime lock.
  InputResult pushImu(ImuSample sample);

  // Records one adapter discontinuity without reaching into either submodule.
  InputResult notifyInputDiscontinuity(InputDiscontinuityReason reason);

  // Copies the complete small public state while holding only the runtime lock.
  CoreState state() const;

#ifdef FAST_LIO_CORE_TESTING
  // Acquires one ordinary lease from the committed fixed pool for tests.
  FrameResultLease acquireResultLeaseForTest();

  // Copies committed fixed-pool observations for tests.
  std::optional<testing::ResultPoolTestSnapshot>
  resultPoolSnapshotForTest() const;

  // Rebuilds the committed map only while a test guarantees an idle worker.
  void rebuildCurrentMapForTest(std::size_t point_count);
#endif

 private:
  /**
   * One worker-owned request to replace every cold estimation owner.
   */
  struct PendingSessionTransition {
    // Whether a committed candidate advances the public session identifier.
    bool increments_session_id = false;
    // Public reason used only for an ID-advancing event batch.
    SessionInterruptionReason reason =
        SessionInterruptionReason::kExternalInputLoss;
    // Optional sole D4-8 trigger consumed by the candidate.
    std::optional<FrontendSessionBootstrap> bootstrap;
  };

  // Maximum simultaneously committed event batch: interruption plus start.
  static constexpr std::size_t kMaximumPendingControlEvents = 2;

  // Returns whether a concurrent stop canceled the startup transaction.
  bool startupWasCanceled() const;

  // Returns Created/resource-failure or Stopped/canceled after a thrown resource.
  StartResult finishFailedStartup();

  // Completes a stop-owned startup cancellation after candidate cleanup.
  StartResult finishCanceledStartup();

  // Advances the explicit worker predicate after one accepted input operation.
  void notifyWorkerOfInputLocked();

  // Queues one cold-session construction and excludes later input immediately.
  void scheduleSessionTransitionLocked(
      bool increments_session_id,
      SessionInterruptionReason reason,
      std::optional<FrontendSessionBootstrap> bootstrap);

  // Returns the dedicated disposition used while a candidate is outstanding.
  InputResult transitioningInputResultLocked() const;

  // Maps the current lifecycle to one input result without running a module.
  InputResult inputResultLocked(bool accepted) const;

  // Latches one fault once and optionally commits its sole terminal event.
  void latchTerminalLocked(
      TerminalFaultReason reason,
      bool commit_event = true);

  // Appends one event without allocation, or reports an invariant overflow.
  bool queueControlEventLocked(ControlEvent event) noexcept;

  // Attempts one already-committed control-event batch in exact vector order.
  bool deliverPendingControlEvents(
      std::unique_lock<std::mutex>& lock);

  // Attempts one committed result callback and maps an exception to terminal.
  bool deliverFrameResult(
      std::unique_lock<std::mutex>& lock,
      FrameResultLease& lease);

  // Constructs and atomically commits one all-cold candidate session.
  bool processPendingSessionTransition(
      std::unique_lock<std::mutex>& lock);

  // Preprocesses one raw frame and returns with the runtime lock released.
  bool processPreprocessingTask(
      std::unique_lock<std::mutex>& lock,
      FrontendPreprocessingTask&& task);

  // Anchors or maps one group and returns with the runtime lock released.
  bool processReadyMeasurement(
      std::unique_lock<std::mutex>& lock,
      MeasurementResult&& measurement);

  // Delivers committed events and serially drains transition/frontend work.
  void workerMain() noexcept;

  const FastLioCoreConfig config_;
  mutable std::mutex mutex_;
  std::condition_variable worker_condition_;
  std::condition_variable lifecycle_condition_;
  CoreState state_;
  ResultCallback result_callback_;
  EventCallback event_callback_;
  std::unique_ptr<detail::ResultPool> result_pool_;
  std::unique_ptr<EstimationSession> session_;
  std::thread worker_;
  bool startup_active_ = false;
  bool startup_cancel_requested_ = false;
  bool worker_gate_open_ = false;
  bool worker_cancel_requested_ = false;
  bool initial_event_hook_pending_ = false;
  bool join_in_progress_ = false;
  bool session_transition_active_ = false;
  std::optional<PendingSessionTransition>
      session_transition_pending_;
  std::vector<ControlEvent> pending_control_events_;
  std::uint64_t input_generation_ = 0;
};

}  // namespace core
}  // namespace fast_lio

#endif  // FAST_LIO_CORE_FAST_LIO_CORE_IMPL_HPP
