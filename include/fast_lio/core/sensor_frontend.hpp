#ifndef FAST_LIO_CORE_SENSOR_FRONTEND_HPP
#define FAST_LIO_CORE_SENSOR_FRONTEND_HPP

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>

#include "fast_lio/core/measurement_group.hpp"
#include "fast_lio/core/mid360_preprocessor.hpp"

namespace fast_lio {
namespace core {

class SensorFrontendRuntimeAccess;

#ifdef FAST_LIO_SENSOR_FRONTEND_TESTING
class SensorFrontendTestAccess;
#endif

/**
 * Maximum accepted interval between adjacent raw IMU timestamps, in seconds.
 *
 * The boundary is inclusive: an interval <= 0.020001 s is valid and a larger
 * interval starts a new frontend epoch. The value is the published slowest
 * Mid-360 IMU period of 20 ms plus 1 us for double timestamp representation;
 * it is not a measured device-jitter limit. This is a fixed core policy, not
 * a SensorFrontendConfig field or ROS parameter.
 */
inline constexpr double kMaxRawImuIntervalSeconds = 0.020001;

/**
 * Construction values owned by SensorFrontend.
 *
 * Contract:
 * - preprocessing is passed to Mid360Preprocessor without changing its units.
 * - With self_sync_enabled false, corrected IMU time is
 *   raw - fixed_lidar_to_imu_offset_seconds.
 * - Enabled self-synchronization is established only when
 *   abs(lidar_raw - latest_corrected_imu) > 1 s. It sets
 *   auto_offset = lidar_raw + 0.1 s - latest_corrected_imu, after which
 *   corrected IMU time is raw + auto_offset. The auto offset replaces rather
 *   than adds to the fixed offset.
 * - Capacity defaults count queued, in-flight, and pending LiDAR frames/points,
 *   complete points per frame, and queued IMU values. Each maximum is inclusive:
 *   20 frames, 80000 points per frame, 400000 total points, and 1000 IMU
 *   values are accepted at the defaults; in-flight and pending each count
 *   toward both LiDAR limits. The next valid IMU insertion starts a new epoch.
 * - The defaults use the published 200000 points/s, typical 10 Hz LiDAR,
 *   maximum 500 Hz IMU, and a conservative two-second window. They are core
 *   input policies, not observed high-water marks or Mid-360 message/device
 *   hard limits, and add no ROS parameters.
 * - The fixed offset must be finite and all four capacities must be positive.
 *
 * IMU noise, extrinsics, processor state, paths, logging, and threading do not
 * belong in this configuration.
 */
struct SensorFrontendConfig {
  // Existing Mid-360 point preprocessing configuration.
  Mid360PreprocessorConfig preprocessing;
  // Enables the confirmed software self-synchronization policy.
  bool self_sync_enabled = false;
  // Fixed LiDAR-to-IMU time offset in seconds; corrected = raw - offset.
  double fixed_lidar_to_imu_offset_seconds = 0.0;
  // Maximum queued plus pending complete LiDAR frames.
  std::size_t max_lidar_frames_including_pending = 20;
  // Maximum number of source points accepted in one LiDAR frame.
  std::size_t max_points_per_frame = 80000;
  // Maximum source points across queued plus pending LiDAR frames.
  std::size_t max_points_including_pending = 400000;
  // Maximum queued IMU samples; an insertion that exceeds it starts an epoch.
  std::size_t max_imu_samples = 1000;
};

/**
 * Result of one push operation before any ROS-side coordination.
 */
enum class PushStatus {
  // The input was retained without evicting an older LiDAR frame.
  kAccepted,
  // The LiDAR input was retained after evicting complete oldest frames.
  kAcceptedWithLidarEviction,
  // The input was rejected without modifying accepted frontend data.
  kRejected
};

/**
 * Input-driven reason for one internal frontend epoch transition.
 *
 * A reason is returned only by the push call that performs the transition.
 * It is not stored for replay and does not imply that the processor, EKF, or
 * map was reset.
 */
enum class ResetReason {
  // A LiDAR source timestamp moved backwards.
  kLidarRawTimeRollback,
  // An IMU source timestamp moved backwards.
  kImuRawTimeRollback,
  // Adjacent raw IMU timestamps exceeded the fixed interval policy.
  kImuRawTimeGap,
  // A valid IMU insertion would exceed max_imu_samples.
  kImuCapacity,
  // Software self-synchronization established a new corrected clock domain.
  kSelfSyncEstablished
};

/**
 * Cumulative capacity evictions and rejections retained across epochs.
 */
struct FrontendCounters {
  // Complete oldest LiDAR frames evicted by the capacity policy.
  std::uint64_t evicted_lidar_frames = 0;
  // LiDAR frames rejected for invalid input or unsatisfied capacity.
  std::uint64_t rejected_lidar_frames = 0;
  // IMU samples rejected before changing accepted frontend state.
  std::uint64_t rejected_imu_samples = 0;
};

/**
 * Values attached only to the preserved ROS 1 unsynchronized-clock warning.
 *
 * Presence means self-synchronization is disabled, at least one earlier LiDAR
 * frame or pending scan and one queued IMU are present, and the absolute
 * difference between these two times is strictly greater than 10 seconds.
 * This is a narrow compatibility diagnostic, not a reset or general event.
 */
struct SensorTimeDifferenceWarning {
  // Source-clock timestamp of the current valid LiDAR frame.
  double lidar_raw_time_seconds;
  // Latest corrected timestamp represented by the current queued IMU state.
  double latest_corrected_imu_time_seconds;
};

/**
 * Value result returned by pushLidar() and pushImu().
 *
 * reset_reason is present exactly when a valid trigger input was accepted as
 * the first item of a new epoch; status is then kAccepted. Rejection and
 * LiDAR eviction never carry a reset reason. kRejected preserves epoch and all
 * accepted input state while incrementing the matching rejection counter.
 * kAcceptedWithLidarEviction is produced only by pushLidar().
 */
struct PushResult {
  // Disposition of the input supplied by this call.
  PushStatus status;
  // Frontend epoch after this call completes.
  std::uint64_t epoch_id;
  // Present exactly on a call that performed an internal epoch transition.
  std::optional<ResetReason> reset_reason;
  // Cumulative capacity-eviction and rejection counters after this call.
  FrontendCounters counters;
  // Present only for the preserved self-sync-disabled >10 s warning.
  std::optional<SensorTimeDifferenceWarning>
      sensor_time_difference_warning;
};

/**
 * Non-blocking measurement acquisition result.
 */
enum class MeasurementStatus {
  // One complete exclusive measurement group is present.
  kReady,
  // Current accepted inputs do not yet form a complete group.
  kNotReady
};

/**
 * Value returned by tryGetMeasurement().
 *
 * measurement is engaged exactly for kReady. Its epoch_id equals this
 * result's epoch_id; kNotReady never exposes stale group storage.
 */
struct MeasurementResult {
  // Ready or not-ready for this attempt.
  MeasurementStatus status;
  // Frontend epoch observed by this attempt.
  std::uint64_t epoch_id;
  // Exclusively owned ready group, absent for not-ready results.
  std::optional<MeasurementGroup> measurement;
  // Exact wall duration of this ready group's one preprocessing pass.
  std::optional<double> preprocessing_duration_seconds;
};

/**
 * Minimal read-only public snapshot of SensorFrontend.
 *
 * Queue contents, pending clouds, timestamps, automatic offsets, capacity
 * high-water marks, and processor/coordinator state remain private.
 */
struct FrontendState {
  // Current logical frontend epoch.
  std::uint64_t epoch_id;
  // Current cumulative capacity-eviction and rejection counters.
  FrontendCounters counters;
};

/**
 * Synchronous ROS-independent Mid-360 LiDAR/IMU frontend.
 *
 * Contract:
 * - pushLidar() accepts exclusive raw-frame input; preprocessing occurs at
 *   most once when tryGetMeasurement() first promotes that frame to pending.
 * - pushImu() receives source-clock seconds. Raw time controls rollback,
 *   equality, and adjacent-interval checks; corrected time only controls
 *   grouping. Equal raw times and intervals <=
 *   kMaxRawImuIntervalSeconds are valid. A corrected IMU time equal to the
 *   pending LiDAR end time belongs to the current group.
 * - Non-finite input is rejected before accepted state changes. LiDAR capacity
 *   rejection and eviction do not start a new epoch; in-flight and pending
 *   frames are never evicted, and eviction removes only complete oldest
 *   unprocessed queued frames.
 *   LiDAR source time and IMU source time/acceleration/angular velocity are
 *   the push-time finite fields. A non-finite derived corrected time or
 *   self-sync offset is rejected before it enters frontend state.
 * - A frame that can never satisfy its own point limits is rejected before
 *   time events. LiDAR rollback precedes self-sync; both precede old-epoch
 *   dynamic capacity. IMU rollback and then raw-time gap precede IMU capacity.
 *   This keeps each legal F trigger as the first item of its new epoch.
 * - Successful LiDAR capacity eviction trims only corrected IMU values at or
 *   before the last successfully removed group's end. It preserves every
 *   later value required by the next retained frame. Rejection performs
 *   neither eviction nor trimming.
 * - Confirmed frontend resets are private input-driven epoch transitions.
 *   They atomically clear frontend queues, pending data, scan/time history,
 *   increment epoch_id, preserve configuration/counters, and report a
 *   one-shot ResetReason. A valid trigger input is accepted as the first item
 *   of the new epoch. There is deliberately no public reset, recovery, or
 *   resume API.
 * - Establishing self-synchronization retains the new auto offset, does not
 *   recalculate old queued IMU values, and retains the triggering LiDAR as the
 *   first new-epoch frame. Every other transition clears the auto offset,
 *   returns to fixed-offset mode, and retains the legal trigger as the first
 *   new-epoch input; an IMU trigger is corrected using the fixed offset after
 *   the transition.
 * - tryGetMeasurement() never waits for a thread, condition variable, I/O, or
 *   additional input. A ready result transfers one non-null cloud and ordered
 *   IMU values without sharing frontend storage.
 *
 * Example:
 *   SensorFrontend frontend({preprocess, false, 0.0});
 *   frontend.pushLidar(std::move(frame));
 *   frontend.pushImu(imu);
 *   MeasurementResult result = frontend.tryGetMeasurement();
 *   if (result.status == MeasurementStatus::kReady) {
 *     MeasurementGroup group = std::move(*result.measurement);
 *   }
 *
 * One owner must serialize all calls; the class creates no worker and is not
 * thread-safe. ROS/Livox conversion and result logging belong in adapters,
 * while IMU prediction, IKFoM, EKF, map state, and runtime fault latching
 * belong downstream. Callers must not access internal queues/preprocessor,
 * retain mutable references, perform cross-module resets, or turn results
 * into a general event bus.
 */
class SensorFrontend {
 public:
  // Validates and owns config; invalid preprocessing, a non-finite offset, or
  // a zero capacity throws std::invalid_argument before state is created.
  explicit SensorFrontend(SensorFrontendConfig config);

  // Destroys private queues and preprocessing state.
  ~SensorFrontend();

  // Validates and consumes one raw LiDAR frame without preprocessing it.
  PushResult pushLidar(Mid360Frame&& frame);

  // Validates and copies one small raw source-clock IMU value.
  PushResult pushImu(ImuSample sample);

  // Attempts to transfer one complete group without waiting for more input.
  MeasurementResult tryGetMeasurement();

  // Returns epoch and cumulative counters by value without exposing internals.
  FrontendState state() const noexcept;

 private:
  friend class SensorFrontendRuntimeAccess;
#ifdef FAST_LIO_SENSOR_FRONTEND_TESTING
  friend class SensorFrontendTestAccess;
#endif

  class Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace core
}  // namespace fast_lio

#endif  // FAST_LIO_CORE_SENSOR_FRONTEND_HPP
