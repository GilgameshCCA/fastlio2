#ifndef FAST_LIO_CORE_SENSOR_FRONTEND_IMPL_HPP
#define FAST_LIO_CORE_SENSOR_FRONTEND_IMPL_HPP

#include <cstddef>
#include <cstdint>
#include <deque>
#include <memory>
#include <optional>
#include <type_traits>

#include "fast_lio/core/sensor_frontend.hpp"
#include "sensor_frontend_runtime_access.hpp"

namespace fast_lio {
namespace core {

/**
 * Private ownership boundary for frontend input and time state.
 *
 * Contract:
 * - sensor_frontend.cpp owns validation, push policy, continuity extraction,
 *   and the public synchronous facade.
 * - sensor_frontend_runtime.cpp owns extraction/preprocessing/commit/grouping
 *   plus capacity and epoch helpers.
 * - Exactly one top-level owner serializes every call; preprocessing alone may
 *   run outside that owner's lock after preparePreprocessing().
 *
 * This source-tree-only definition is not installed. Other modules must use
 * SensorFrontend or SensorFrontendRuntimeAccess and must not inspect, retain,
 * or mutate this state directly.
 */
class SensorFrontend::Impl {
 public:
  // Takes ownership of validated configuration and constructs preprocessing.
  explicit Impl(SensorFrontendConfig config);

  // Validates and moves one frame under rollback, self-sync, and capacity.
  PushResult pushLidar(Mid360Frame&& frame);

  // Validates and stores one IMU under rollback, gap, and capacity priority.
  PushResult pushImu(ImuSample sample);

  // Moves the current anchored LiDAR transition's sole legal trigger.
  FrontendContinuityTransition extractLidarTransition(
      Mid360Frame&& rejected_input);

  // Moves the current anchored IMU transition's sole legal trigger.
  FrontendContinuityTransition extractImuTransition();

  // Applies one extracted trigger and optional self-sync domain to fresh state.
  void applySessionBootstrap(
      FrontendSessionBootstrap&& bootstrap);

  // Extracts at most one raw frame while preserving its capacity reservation.
  std::optional<FrontendPreprocessingTask> preparePreprocessing();

  // Runs the sole preprocessing pass without changing epoch-owned input state.
  FrontendPreprocessingResult preprocess(
      FrontendPreprocessingTask&& task);

  // Commits only a candidate still owned by the current epoch and sequence.
  FrontendPreprocessingCommitStatus commitPreprocessing(
      FrontendPreprocessingResult&& result);

  // Transfers at most one complete group from an already processed scan.
  MeasurementResult tryGetReadyMeasurement();

  // Preserves the public synchronous preprocess-then-group behavior.
  MeasurementResult tryGetMeasurement();

  // Returns the deliberately small public state snapshot by value.
  FrontendState state() const noexcept;

 private:
#ifdef FAST_LIO_SENSOR_FRONTEND_TESTING
  friend class SensorFrontendTestAccess;
#endif

  using PointCloud = pcl::PointCloud<pcl::PointXYZINormal>;

  // Owns one processed frame and its fixed scan interval until transfer.
  struct PendingLidar {
    double begin_time_seconds;
    double end_time_seconds;
    std::size_t source_point_count;
    double preprocessing_duration_seconds;
    std::unique_ptr<PointCloud> cloud;
  };

  // Reserves one extracted raw frame against capacity until commit or reset.
  struct InFlightLidar {
    FrontendPreprocessingToken token;
    std::size_t source_point_count;
  };

  static_assert(
      std::is_nothrow_move_constructible<PendingLidar>::value,
      "pending LiDAR commit must not throw");
  static_assert(
      std::is_nothrow_move_constructible<MeasurementResult>::value,
      "ready measurement commit must not throw");
  static_assert(
      std::is_nothrow_move_constructible<Mid360Frame>::value,
      "prepared LiDAR epoch commit must not throw");
  static_assert(
      std::is_nothrow_move_constructible<GroupedImuSample>::value,
      "prepared IMU epoch commit must not throw");

  // Returns whether this LiDAR frame establishes the automatic time domain.
  bool shouldEstablishSelfSync(
      double lidar_raw_time_seconds) const noexcept;

  // Returns the exact values for the preserved >10 s ROS warning trigger.
  std::optional<SensorTimeDifferenceWarning>
  sensorTimeDifferenceWarning(
      double lidar_raw_time_seconds) const noexcept;

  // Applies either the established automatic offset or the fixed offset.
  double correctImuTime(double raw_time_seconds) const noexcept;

  // Applies only the configured fixed offset after a non-self-sync transition.
  double correctFixedImuTime(double raw_time_seconds) const noexcept;

  // Returns source points owned by queued, in-flight, and pending LiDAR.
  std::size_t lidarSourcePointCount() const noexcept;

  // Returns complete LiDAR ownership slots across every processing stage.
  std::size_t lidarFrameCount() const noexcept;

#ifdef FAST_LIO_SENSOR_FRONTEND_TESTING
  // Records lifetime logical maxima after one accepted test-build mutation.
  void recordTestHighWaterMarks() noexcept;
#endif

  // Finds the smallest complete queued prefix whose eviction admits a frame.
  std::optional<std::size_t> requiredLidarEvictions(
      std::size_t incoming_point_count) const noexcept;

  // Removes only the IMU prefix owned by the last successfully removed group.
  void trimObsoleteImuAfterLidarEviction() noexcept;

  // Clears all epoch-local input, scan, anchor, and clock-domain state.
  void resetEpochState() noexcept;

  // Commits a prepared LiDAR trigger as the only frame of a new epoch.
  void beginLidarEpoch(
      double trigger_raw_time_seconds,
      std::optional<double> auto_offset_seconds,
      std::deque<Mid360Frame>& next_lidar_queue) noexcept;

  // Commits a prepared fixed-domain IMU trigger as a new epoch's first sample.
  void beginImuEpoch(
      double trigger_raw_time_seconds,
      double trigger_corrected_time_seconds,
      std::deque<GroupedImuSample>& next_imu_queue) noexcept;

  // Rejects one LiDAR without changing accepted state other than its counter.
  PushResult rejectLidar(
      std::optional<SensorTimeDifferenceWarning> time_warning =
          std::nullopt) noexcept;

  // Rejects one IMU without changing accepted state other than its counter.
  PushResult rejectImu() noexcept;

  // Builds one push result for the current frontend epoch and counters.
  PushResult makePushResult(
      PushStatus status,
      std::optional<ResetReason> reset_reason,
      std::optional<SensorTimeDifferenceWarning> time_warning =
          std::nullopt) const noexcept;

  SensorFrontendConfig config_;
  Mid360Preprocessor preprocessor_;
  std::deque<Mid360Frame> lidar_queue_;
  std::deque<GroupedImuSample> imu_queue_;
  std::optional<InFlightLidar> in_flight_lidar_;
  std::optional<PendingLidar> pending_lidar_;
  std::optional<double> last_raw_lidar_time_seconds_;
  std::optional<double> last_raw_imu_time_seconds_;
  std::optional<double> latest_corrected_imu_time_seconds_;
  std::optional<double> auto_offset_seconds_;
  std::optional<double>
      last_successfully_removed_group_end_time_seconds_;
  double lidar_mean_scan_time_seconds_ = 0.0;
  std::size_t scan_statistics_count_ = 0;
  std::uint64_t epoch_id_ = 0;
  std::uint64_t next_preprocessing_sequence_ = 0;
  FrontendCounters counters_{};
  FrontendContinuityCause last_continuity_cause_ =
      FrontendContinuityCause::kNone;
#ifdef FAST_LIO_SENSOR_FRONTEND_TESTING
  std::uint64_t preprocessing_calls_ = 0;
  std::size_t lidar_frames_high_water_mark_ = 0;
  std::size_t lidar_source_points_high_water_mark_ = 0;
  std::size_t imu_samples_high_water_mark_ = 0;
  std::size_t pending_lidar_frames_high_water_mark_ = 0;
  std::size_t pending_source_points_high_water_mark_ = 0;
  std::size_t pending_output_points_high_water_mark_ = 0;
#endif
};

}  // namespace core
}  // namespace fast_lio

#endif  // FAST_LIO_CORE_SENSOR_FRONTEND_IMPL_HPP
