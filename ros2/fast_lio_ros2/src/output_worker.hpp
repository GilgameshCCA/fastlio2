#ifndef FAST_LIO_ROS2_OUTPUT_WORKER_HPP
#define FAST_LIO_ROS2_OUTPUT_WORKER_HPP

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <thread>

#include "output_sink.hpp"

namespace fast_lio {
namespace ros2 {

/**
 * One-shot release/acquire latch used before ROS context invalidation.
 *
 * The node writes any shutdown-owned state before requestNodeShutdown(). The
 * output thread calls classify() with an acquire load before and after sinks.
 * The latch is monotonic and never represents a consumer failure by itself.
 */
class ShutdownLatch {
 public:
  // Publishes a permanent node-requested shutdown with release ordering.
  void requestNodeShutdown() noexcept;

  // Returns the latch using acquire ordering for dependent shutdown state.
  bool nodeShutdownRequested() const noexcept;

  // Classifies node/external cancellation or returns no cancellation.
  std::optional<CancellationReason> classify(bool context_valid) const noexcept;

 private:
  std::atomic<bool> node_shutdown_requested_{false};
};

/**
 * Single condition-waiting consumer for OutputChannel and one serial sink.
 *
 * start() creates at most one thread. The worker never holds the channel lock
 * while invoking OutputSink, and every terminal path closes/releases pending
 * work before publishing a fixed TerminalSnapshot and invoking one immutable
 * completion observer. The observer may wake an owning context but must not
 * join this worker. closeAndJoin() is the normal drain/finalize path;
 * requestCancellation() truncates pending work.
 */
class OutputWorker {
 public:
  /** Immutable terminal state observer invoked after snapshot publication. */
  using TerminalCompletionFunction =
      std::function<void(const TerminalSnapshot&)>;

  // Frozen upper bound from one in-flight item plus all fixed channel slots.
  static constexpr std::size_t kMaximumShutdownWorkUnits = 15;

  // Retains dependencies and one post-publication completion observer.
  OutputWorker(
      std::shared_ptr<OutputChannel> channel,
      std::shared_ptr<OutputSink> sink,
      TerminalCompletionFunction terminal_completion = {});

  // Closes the channel and joins any started worker without throwing.
  ~OutputWorker();

  // Worker synchronization and ownership cannot be copied.
  OutputWorker(const OutputWorker&) = delete;
  // Worker synchronization and ownership cannot be copy-assigned.
  OutputWorker& operator=(const OutputWorker&) = delete;
  // A live worker thread cannot be moved.
  OutputWorker(OutputWorker&&) = delete;
  // A live worker thread cannot be move-assigned.
  OutputWorker& operator=(OutputWorker&&) = delete;

  // Starts the one-shot worker thread and reports thread creation failure.
  bool start() noexcept;

  // Requests normal close and joins; repeated concurrent calls are harmless.
  void closeAndJoin() noexcept;

  // Latches lifecycle cancellation and wakes the worker without joining it.
  bool requestCancellation(CancellationReason reason);

  // Joins a finished or closing worker; repeated concurrent calls are safe.
  void join() noexcept;

  // Waits with a caller-supplied bound for the terminal snapshot to publish.
  bool waitUntilFinished(std::chrono::milliseconds timeout) const;

  // Copies current published terminal state without exposing worker storage.
  TerminalSnapshot terminalSnapshot() const;

 private:
  // Runs the strict ordered/idle-diagnostic/lifecycle scheduling loop.
  void run() noexcept;

  // Processes one move-only ordered source and returns true when terminal.
  bool handleOrdered(OrderedChannelItem item, TerminalSnapshot& terminal);

  // Applies conversion and eleven frozen sinks to one retained result.
  bool handleResult(QueuedFrameResult result, TerminalSnapshot& terminal);

  // Applies the closed per-event sink sequence to one control event.
  bool handleControlEvent(
      QueuedControlEvent event,
      TerminalSnapshot& terminal);

  // Processes one producer fault as a terminal ordered source.
  bool handleAdapterFault(
      QueuedAdapterFault fault,
      TerminalSnapshot& terminal);

  // Processes one idle diagnostic snapshot or terminates on sink failure.
  bool handleDiagnostics(
      InputDiagnosticsSnapshot diagnostics,
      TerminalSnapshot& terminal);

  // Runs normal final sinks after a closed and drained channel.
  void handleLifecycle(TerminalSnapshot& terminal);

  // Releases pending work and publishes exactly one finished snapshot.
  void finish(TerminalSnapshot terminal, bool current_work_unit);

  // Stores a secondary cause without replacing an already selected primary.
  static void addSecondaryCause(
      TerminalSnapshot& terminal,
      TerminationCause cause);

  std::shared_ptr<OutputChannel> channel_;
  std::shared_ptr<OutputSink> sink_;
  TerminalCompletionFunction terminal_completion_;
  mutable std::mutex state_mutex_;
  mutable std::condition_variable state_condition_;
  std::mutex join_mutex_;
  std::thread thread_;
  bool start_attempted_ = false;
  TerminalSnapshot terminal_snapshot_;
  std::optional<std::uint64_t> last_completed_sequence_;
  std::uint64_t fully_consumed_count_ = 0;
};

}  // namespace ros2
}  // namespace fast_lio

#endif  // FAST_LIO_ROS2_OUTPUT_WORKER_HPP
