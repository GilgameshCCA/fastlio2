#ifndef FAST_LIO_CORE_FAST_LIO_CORE_HPP
#define FAST_LIO_CORE_FAST_LIO_CORE_HPP

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>

#include "fast_lio/core/fast_lio_config.hpp"
#include "fast_lio/core/fast_lio_export.hpp"
#include "fast_lio/core/fast_lio_result.hpp"
#include "fast_lio/core/sensor_data.hpp"

namespace fast_lio {
namespace core {
namespace testing {
class FastLioCoreTestAccess;
}  // namespace testing

/**
 * Installed ROS-independent asynchronous FAST-LIO2 runtime contract.
 *
 * Contract:
 * - Construction validates and copies configuration but creates no session,
 *   result pool, or thread. A new object is Created without a session.
 * - Both callbacks must be registered while Created. start() transactionally
 *   creates the fixed pool, candidate session, and one worker thread before it
 *   commits Running, session 1, and the first SessionStarted event batch.
 * - pushLidar(), pushImu(), and notifyInputDiscontinuity() take only the short
 *   runtime-state lock. They do not wait for preprocessing, mapping, callbacks,
 *   output space, ROS, files, or additional sensor input.
 * - Public sensor time is source-clock seconds; IMU values are Mid-360 native
 *   specific force `g` and angular velocity `rad/s`. The core never detects
 *   units, rotates them at this boundary, or converts specific force to SI.
 * - The worker serially owns every MappingEngine call. stop() cancels work not
 *   yet inside process(), waits for entered work and submitted callbacks, and
 *   joins the worker before returning Stopped.
 * - Invalid construction configuration throws std::invalid_argument. Runtime
 *   input errors return InputStatus, startup resource errors return StartStatus,
 *   and callback exceptions latch one terminal callback fault without retry.
 *
 * Example:
 *   FastLioCore core(config);
 *   core.setResultCallback(move_result_to_bounded_queue);
 *   core.setEventCallback(record_control_event);
 *   if (core.start().status == StartStatus::kSuccess) {
 *     core.pushLidar(std::move(frame));
 *     core.pushImu(sample);
 *   }
 *   core.stop();
 *
 * Callbacks execute on the core worker thread and must not block, throw, or
 * reenter start(), stop(), destruction, or any input API; state() alone may be
 * called from a callback. This interface does not expose internal frontend,
 * filter, map, PCL storage, synchronization, thread, ROS, or adapter state.
 */

/**
 * Complete single-use lifecycle of one FastLioCore instance.
 */
enum class CoreLifecycle {
  kCreated,
  kStarting,
  kRunning,
  kTerminal,
  kStopping,
  kStopped,
};

/**
 * Outcome of one start() attempt.
 */
enum class StartStatus {
  // Running, session 1, and its first event batch were committed.
  kSuccess,
  // This caller did not observe Created or required callbacks were absent.
  kRejected,
  // A concurrent stop canceled the uncommitted startup transaction.
  kCanceled,
  // Candidate resources failed before commit; retry is allowed if still Created.
  kResourceFailure,
};

/**
 * Value returned by start() at the startup linearization boundary.
 */
struct StartResult {
  // Disposition of this attempt.
  StartStatus status = StartStatus::kRejected;
  // Lifecycle committed at this attempt's startup linearization point.
  // Callbacks or stop() may advance current state before start() returns;
  // use state() when a return-time snapshot is required.
  CoreLifecycle lifecycle = CoreLifecycle::kCreated;
  // Present only after a session identifier was committed.
  std::optional<std::uint64_t> session_id;
};

/**
 * Disposition of one public input or discontinuity notification.
 */
enum class InputStatus {
  // The supplied value or notification was accepted.
  kAccepted,
  // The supplied sensor value was invalid and rejected.
  kRejected,
  // A startup or cold-session replacement currently excludes later input.
  kTransitioning,
  // The object remains Created and has never started.
  kNotRunning,
  // Stop has linearized or the object is already Stopped.
  kStopped,
  // A terminal algorithm, invariant, or callback fault excludes input.
  kTerminal,
};

/**
 * Adapter-visible reason that input continuity was lost before core entry.
 *
 * This is deliberately a single semantic notification, not a public reset,
 * relocation, state-splice, or arbitrary session-control API.
 */
enum class InputDiscontinuityReason {
  kExternalInputLoss,
};

/**
 * Cumulative input counts retained across cold estimation sessions.
 */
struct InputCounters {
  // Sensor values accepted at the public boundary.
  std::uint64_t accepted_lidar_frames = 0;
  std::uint64_t accepted_imu_samples = 0;
  // Sensor values rejected before entering accepted session state.
  std::uint64_t rejected_lidar_frames = 0;
  std::uint64_t rejected_imu_samples = 0;
  // Old complete LiDAR frames evicted by the fixed frontend capacity policy.
  std::uint64_t evicted_lidar_frames = 0;
  // Explicit adapter discontinuity notifications accepted by the core.
  std::uint64_t input_discontinuities = 0;
};

/**
 * Result of one thread-safe input-boundary operation.
 */
struct InputResult {
  // Disposition of the supplied value or notification.
  InputStatus status = InputStatus::kNotRunning;
  // Current or most recently committed session, absent before first start.
  std::optional<std::uint64_t> session_id;
  // Cumulative input counts after this call linearizes.
  InputCounters counters;
};

/**
 * Cumulative asynchronous output counts retained across sessions.
 */
struct OutputCounters {
  // Eligible results successfully offered to the result callback.
  std::uint64_t delivered_frame_results = 0;
  // Eligible results dropped because no fixed result-pool slot was free.
  std::uint64_t pool_exhausted_frame_results = 0;
  // Control events whose callback was attempted.
  std::uint64_t attempted_control_events = 0;
};

/**
 * Small read-only value snapshot returned by FastLioCore::state().
 *
 * The snapshot never exposes queues, pending input, locks, a worker handle,
 * frontend internals, filter/map objects, or a mutable reference.
 */
struct CoreState {
  // Current lifecycle.
  CoreLifecycle lifecycle = CoreLifecycle::kCreated;
  // Current or most recently committed session, absent before first start.
  std::optional<std::uint64_t> session_id;
  // Cross-session public input and asynchronous output counts.
  InputCounters inputs;
  OutputCounters outputs;
  // Present exactly after a terminal cause has been latched.
  std::optional<TerminalFaultReason> terminal_fault;
  // True after the control-event callback throws; no retry is attempted.
  bool event_delivery_failed = false;
};

/**
 * Required result callback invoked synchronously on the core worker thread.
 */
using ResultCallback = std::function<void(FrameResultLease&&)>;

/**
 * Required ordered control-event callback invoked on the core worker thread.
 */
using EventCallback = std::function<void(const ControlEvent&)>;

/**
 * Single-owner asynchronous FAST-LIO2 core facade.
 *
 * Its PIMPL owns all mutable implementation state. One instance supports at
 * most one successful start and one terminal stop; use a new instance for a
 * later run. Separate instances do not share estimation state.
 */
class FAST_LIO_CORE_API FastLioCore {
 public:
  // Validates and copies config, leaving a Created object with no session.
  explicit FastLioCore(FastLioCoreConfig config);
  // Stops and joins a started instance before releasing hidden state.
  ~FastLioCore();

  // Runtime and callback ownership cannot be copied.
  FastLioCore(const FastLioCore&) = delete;
  // Runtime and callback ownership cannot be copy-assigned.
  FastLioCore& operator=(const FastLioCore&) = delete;
  // A live synchronization address cannot change through a move.
  FastLioCore(FastLioCore&&) = delete;
  // A live synchronization address cannot change through move assignment.
  FastLioCore& operator=(FastLioCore&&) = delete;

  // Registers the sole result callback; succeeds only while Created.
  bool setResultCallback(ResultCallback callback);
  // Registers the sole control-event callback; succeeds only while Created.
  bool setEventCallback(EventCallback callback);

  // Attempts the one startup transaction; resource failure is returned by value.
  StartResult start();
  // Permanently stops this instance and joins its worker; repeated calls succeed.
  void stop() noexcept;

  // Transfers one Mid-360 frame into the active session input boundary.
  InputResult pushLidar(Mid360Frame&& frame);
  // Copies one small native-unit IMU value into the active session boundary.
  InputResult pushImu(ImuSample sample);
  // Reports adapter-side loss; it cannot inject or splice estimation state.
  InputResult notifyInputDiscontinuity(InputDiscontinuityReason reason);

  // Copies the current lifecycle, session, counters, and terminal status.
  CoreState state() const;

 private:
  class Impl;
  std::unique_ptr<Impl> impl_;

  friend class testing::FastLioCoreTestAccess;
};

}  // namespace core
}  // namespace fast_lio

#endif  // FAST_LIO_CORE_FAST_LIO_CORE_HPP
