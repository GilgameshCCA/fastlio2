#include "fast_lio/core/sensor_frontend.hpp"

#ifdef FAST_LIO_SENSOR_FRONTEND_TESTING
#include "sensor_frontend_test_access.hpp"
#endif

#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <optional>
#include <stdexcept>
#include <type_traits>
#include <utility>
#include <vector>

namespace fast_lio {
namespace core {
namespace {

// Preserved ROS 1 warning threshold; equality remains non-warning.
constexpr double kUnsynchronizedWarningThresholdSeconds = 10.0;

// Returns whether every source-clock and payload field of one IMU is finite.
bool isFiniteImuSample(const ImuSample& sample) noexcept {
  if (!std::isfinite(sample.raw_timestamp_seconds)) {
    return false;
  }
  for (const double value : sample.linear_acceleration) {
    if (!std::isfinite(value)) {
      return false;
    }
  }
  for (const double value : sample.angular_velocity) {
    if (!std::isfinite(value)) {
      return false;
    }
  }
  return true;
}

// Returns whether appending a logical size stays within an inclusive limit.
bool fitsInclusiveLimit(
    std::size_t current,
    std::size_t incoming,
    std::size_t limit) noexcept {
  return current <= limit && incoming <= limit - current;
}

// Rejects frontend-only configuration errors before private state is created.
void validateSensorFrontendConfig(const SensorFrontendConfig& config) {
  if (!std::isfinite(config.fixed_lidar_to_imu_offset_seconds)) {
    throw std::invalid_argument(
        "fixed LiDAR-to-IMU time offset must be finite");
  }
  if (config.max_lidar_frames_including_pending == 0 ||
      config.max_points_per_frame == 0 ||
      config.max_points_including_pending == 0 ||
      config.max_imu_samples == 0) {
    throw std::invalid_argument("sensor frontend capacities must be positive");
  }
}

}  // namespace

/**
 * Private ownership boundary for frontend input and time state.
 *
 * The frontend owns raw LiDAR until its first preprocessing pass, one pending
 * processed scan, corrected-time IMU values, scan-duration statistics, the
 * last removed-group trimming anchor, and all
 * confirmed validation, capacity, and input-driven epoch transitions.
 */
class SensorFrontend::Impl {
 public:
  // Takes ownership of validated configuration and constructs preprocessing.
  explicit Impl(SensorFrontendConfig config)
      : config_(std::move(config)),
        preprocessor_(config_.preprocessing) {}

  // Validates and moves one frame under rollback, self-sync, and capacity
  // priority.
  PushResult pushLidar(Mid360Frame&& frame) {
    const double raw_time = frame.timestamp_seconds;
    const std::size_t source_point_count = frame.points.size();
    if (!std::isfinite(raw_time) ||
        source_point_count > config_.max_points_per_frame ||
        source_point_count > config_.max_points_including_pending) {
      return rejectLidar();
    }

    if (last_raw_lidar_time_seconds_.has_value() &&
        raw_time < *last_raw_lidar_time_seconds_) {
      std::deque<Mid360Frame> next_lidar_queue;
      next_lidar_queue.push_back(std::move(frame));
      beginLidarEpoch(
          raw_time, std::nullopt, next_lidar_queue);
#ifdef FAST_LIO_SENSOR_FRONTEND_TESTING
      recordTestHighWaterMarks();
#endif
      return makePushResult(
          PushStatus::kAccepted,
          ResetReason::kLidarRawTimeRollback);
    }

    if (shouldEstablishSelfSync(raw_time)) {
      const double auto_offset =
          raw_time + 0.1 - *latest_corrected_imu_time_seconds_;
      if (!std::isfinite(auto_offset)) {
        return rejectLidar();
      }
      std::deque<Mid360Frame> next_lidar_queue;
      next_lidar_queue.push_back(std::move(frame));
      beginLidarEpoch(
          raw_time, auto_offset, next_lidar_queue);
#ifdef FAST_LIO_SENSOR_FRONTEND_TESTING
      recordTestHighWaterMarks();
#endif
      return makePushResult(
          PushStatus::kAccepted,
          ResetReason::kSelfSyncEstablished);
    }

    const std::optional<SensorTimeDifferenceWarning> time_warning =
        sensorTimeDifferenceWarning(raw_time);
    const std::optional<std::size_t> eviction_count =
        requiredLidarEvictions(source_point_count);
    if (!eviction_count.has_value()) {
      return rejectLidar(time_warning);
    }

    lidar_queue_.push_back(std::move(frame));
    for (std::size_t index = 0; index < *eviction_count; ++index) {
      lidar_queue_.pop_front();
    }
    counters_.evicted_lidar_frames += *eviction_count;
    if (*eviction_count > 0) {
      trimObsoleteImuAfterLidarEviction();
    }
    last_raw_lidar_time_seconds_ = raw_time;
#ifdef FAST_LIO_SENSOR_FRONTEND_TESTING
    recordTestHighWaterMarks();
#endif
    return makePushResult(
        *eviction_count > 0
            ? PushStatus::kAcceptedWithLidarEviction
            : PushStatus::kAccepted,
        std::nullopt,
        time_warning);
  }

  // Validates and stores one IMU under rollback, gap, and capacity priority.
  PushResult pushImu(ImuSample sample) {
    if (!isFiniteImuSample(sample)) {
      return rejectImu();
    }

    const double raw_time = sample.raw_timestamp_seconds;
    std::optional<ResetReason> reset_reason;
    if (last_raw_imu_time_seconds_.has_value()) {
      if (raw_time < *last_raw_imu_time_seconds_) {
        reset_reason = ResetReason::kImuRawTimeRollback;
      } else if (
          raw_time - *last_raw_imu_time_seconds_ >
          kMaxRawImuIntervalSeconds) {
        reset_reason = ResetReason::kImuRawTimeGap;
      }
    }
    if (!reset_reason.has_value() &&
        imu_queue_.size() >= config_.max_imu_samples) {
      reset_reason = ResetReason::kImuCapacity;
    }

    const double corrected_time = reset_reason.has_value()
        ? correctFixedImuTime(raw_time)
        : correctImuTime(raw_time);
    if (!std::isfinite(corrected_time)) {
      return rejectImu();
    }

    if (reset_reason.has_value()) {
      std::deque<GroupedImuSample> next_imu_queue;
      next_imu_queue.push_back(
          GroupedImuSample{std::move(sample), corrected_time});
      beginImuEpoch(raw_time, corrected_time, next_imu_queue);
#ifdef FAST_LIO_SENSOR_FRONTEND_TESTING
      recordTestHighWaterMarks();
#endif
      return makePushResult(PushStatus::kAccepted, reset_reason);
    }

    imu_queue_.push_back(
        GroupedImuSample{std::move(sample), corrected_time});
    last_raw_imu_time_seconds_ = raw_time;
    latest_corrected_imu_time_seconds_ = corrected_time;
#ifdef FAST_LIO_SENSOR_FRONTEND_TESTING
    recordTestHighWaterMarks();
#endif
    return makePushResult(PushStatus::kAccepted, std::nullopt);
  }

  // Promotes at most one raw frame and transfers at most one complete group.
  MeasurementResult tryGetMeasurement() {
    if (!pending_lidar_.has_value() && !lidar_queue_.empty()) {
      auto cloud = std::make_unique<PointCloud>();
      const Mid360Frame& frame = lidar_queue_.front();
      const auto preprocessing_start = std::chrono::steady_clock::now();
      preprocessor_.process(frame, *cloud);
      const double preprocessing_duration_seconds =
          std::chrono::duration<double>(
              std::chrono::steady_clock::now() -
              preprocessing_start).count();

      double next_mean_scan_time_seconds =
          lidar_mean_scan_time_seconds_;
      std::size_t next_scan_statistics_count =
          scan_statistics_count_;
      double scan_duration_seconds = next_mean_scan_time_seconds;
      if (cloud->size() > 1) {
        const double measured_duration_seconds =
            static_cast<double>(cloud->points.back().curvature) / 1000.0;
        if (measured_duration_seconds >=
            0.5 * next_mean_scan_time_seconds) {
          ++next_scan_statistics_count;
          scan_duration_seconds = measured_duration_seconds;
          next_mean_scan_time_seconds +=
              (measured_duration_seconds -
               next_mean_scan_time_seconds) /
              static_cast<double>(next_scan_statistics_count);
        }
      }

      PendingLidar next_pending{
          frame.timestamp_seconds,
          frame.timestamp_seconds + scan_duration_seconds,
          frame.points.size(),
          preprocessing_duration_seconds,
          std::move(cloud)};
      pending_lidar_.emplace(std::move(next_pending));
      lidar_queue_.pop_front();
      lidar_mean_scan_time_seconds_ =
          next_mean_scan_time_seconds;
      scan_statistics_count_ = next_scan_statistics_count;
#ifdef FAST_LIO_SENSOR_FRONTEND_TESTING
      ++preprocessing_calls_;
      recordTestHighWaterMarks();
#endif
    }

    if (!pending_lidar_.has_value() || imu_queue_.empty() ||
        imu_queue_.back().corrected_timestamp_seconds <
            pending_lidar_->end_time_seconds) {
      return MeasurementResult{
          MeasurementStatus::kNotReady,
          epoch_id_,
          std::nullopt,
          std::nullopt};
    }

    std::size_t grouped_imu_count = 0;
    while (grouped_imu_count < imu_queue_.size() &&
           imu_queue_[grouped_imu_count].corrected_timestamp_seconds <=
               pending_lidar_->end_time_seconds) {
      ++grouped_imu_count;
    }

    std::vector<GroupedImuSample> grouped_imu;
    grouped_imu.reserve(grouped_imu_count);
    for (std::size_t index = 0; index < grouped_imu_count; ++index) {
      grouped_imu.push_back(imu_queue_[index]);
    }

    MeasurementResult result{
        MeasurementStatus::kReady,
        epoch_id_,
        MeasurementGroup{
            epoch_id_,
            pending_lidar_->begin_time_seconds,
            pending_lidar_->end_time_seconds,
            nullptr,
            std::move(grouped_imu)},
        pending_lidar_->preprocessing_duration_seconds};
    result.measurement->lidar = std::move(pending_lidar_->cloud);
    for (std::size_t index = 0; index < grouped_imu_count; ++index) {
      imu_queue_.pop_front();
    }
    last_successfully_removed_group_end_time_seconds_ =
        pending_lidar_->end_time_seconds;
    pending_lidar_.reset();
    return result;
  }

  // Returns the deliberately small public state snapshot by value.
  FrontendState state() const noexcept {
    return FrontendState{epoch_id_, counters_};
  }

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
      double lidar_raw_time_seconds) const noexcept {
    return config_.self_sync_enabled &&
        !auto_offset_seconds_.has_value() &&
        latest_corrected_imu_time_seconds_.has_value() &&
        std::abs(
            lidar_raw_time_seconds -
            *latest_corrected_imu_time_seconds_) > 1.0;
  }

  // Returns the exact values for the preserved >10 s ROS warning trigger.
  std::optional<SensorTimeDifferenceWarning> sensorTimeDifferenceWarning(
      double lidar_raw_time_seconds) const noexcept {
    const bool has_lidar =
        pending_lidar_.has_value() || !lidar_queue_.empty();
    if (config_.self_sync_enabled ||
        !has_lidar ||
        imu_queue_.empty() ||
        !latest_corrected_imu_time_seconds_.has_value() ||
        std::abs(
            lidar_raw_time_seconds -
            *latest_corrected_imu_time_seconds_) <=
            kUnsynchronizedWarningThresholdSeconds) {
      return std::nullopt;
    }
    return SensorTimeDifferenceWarning{
        lidar_raw_time_seconds,
        *latest_corrected_imu_time_seconds_};
  }

  // Applies either the established automatic offset or the fixed offset.
  double correctImuTime(double raw_time_seconds) const noexcept {
    if (auto_offset_seconds_.has_value()) {
      return raw_time_seconds + *auto_offset_seconds_;
    }
    return correctFixedImuTime(raw_time_seconds);
  }

  // Applies only the configured fixed offset after a non-self-sync F.
  double correctFixedImuTime(double raw_time_seconds) const noexcept {
    return raw_time_seconds -
        config_.fixed_lidar_to_imu_offset_seconds;
  }

  // Returns source points currently owned by queued and pending LiDAR.
  std::size_t lidarSourcePointCount() const noexcept {
    std::size_t point_count = pending_lidar_.has_value()
        ? pending_lidar_->source_point_count
        : 0;
    for (const Mid360Frame& frame : lidar_queue_) {
      point_count += frame.points.size();
    }
    return point_count;
  }

#ifdef FAST_LIO_SENSOR_FRONTEND_TESTING
  // Records lifetime logical maxima after one accepted test-build mutation.
  void recordTestHighWaterMarks() noexcept {
    const std::size_t pending_frames =
        pending_lidar_.has_value() ? 1U : 0U;
    lidar_frames_high_water_mark_ = std::max(
        lidar_frames_high_water_mark_,
        lidar_queue_.size() + pending_frames);
    lidar_source_points_high_water_mark_ = std::max(
        lidar_source_points_high_water_mark_,
        lidarSourcePointCount());
    imu_samples_high_water_mark_ = std::max(
        imu_samples_high_water_mark_, imu_queue_.size());
    pending_lidar_frames_high_water_mark_ = std::max(
        pending_lidar_frames_high_water_mark_, pending_frames);
    if (pending_lidar_.has_value()) {
      pending_source_points_high_water_mark_ = std::max(
          pending_source_points_high_water_mark_,
          pending_lidar_->source_point_count);
      pending_output_points_high_water_mark_ = std::max(
          pending_output_points_high_water_mark_,
          pending_lidar_->cloud->size());
    }
  }
#endif

  // Finds the smallest complete queued prefix whose eviction admits a frame.
  std::optional<std::size_t> requiredLidarEvictions(
      std::size_t incoming_point_count) const noexcept {
    std::size_t retained_frame_count =
        lidar_queue_.size() + (pending_lidar_.has_value() ? 1U : 0U);
    std::size_t retained_point_count = lidarSourcePointCount();
    std::size_t eviction_count = 0;

    while (!fitsInclusiveLimit(
               retained_frame_count, 1,
               config_.max_lidar_frames_including_pending) ||
           !fitsInclusiveLimit(
               retained_point_count, incoming_point_count,
               config_.max_points_including_pending)) {
      if (eviction_count == lidar_queue_.size()) {
        return std::nullopt;
      }
      --retained_frame_count;
      retained_point_count -=
          lidar_queue_[eviction_count].points.size();
      ++eviction_count;
    }
    return eviction_count;
  }

  // Removes only the IMU prefix owned by the last successfully removed group.
  void trimObsoleteImuAfterLidarEviction() noexcept {
    if (!last_successfully_removed_group_end_time_seconds_.has_value()) {
      return;
    }
    while (!imu_queue_.empty() &&
           imu_queue_.front().corrected_timestamp_seconds <=
               *last_successfully_removed_group_end_time_seconds_) {
      imu_queue_.pop_front();
    }
  }

  // Clears all epoch-local input, scan, anchor, and clock-domain state.
  void resetEpochState() noexcept {
    lidar_queue_.clear();
    imu_queue_.clear();
    pending_lidar_.reset();
    last_raw_lidar_time_seconds_.reset();
    last_raw_imu_time_seconds_.reset();
    latest_corrected_imu_time_seconds_.reset();
    auto_offset_seconds_.reset();
    last_successfully_removed_group_end_time_seconds_.reset();
    lidar_mean_scan_time_seconds_ = 0.0;
    scan_statistics_count_ = 0;
    ++epoch_id_;
  }

  // Commits a prepared LiDAR trigger as the only frame of a new epoch.
  void beginLidarEpoch(
      double trigger_raw_time_seconds,
      std::optional<double> auto_offset_seconds,
      std::deque<Mid360Frame>& next_lidar_queue) noexcept {
    resetEpochState();
    lidar_queue_.swap(next_lidar_queue);
    last_raw_lidar_time_seconds_ = trigger_raw_time_seconds;
    auto_offset_seconds_ = auto_offset_seconds;
  }

  // Commits a prepared fixed-domain IMU trigger as a new epoch's first sample.
  void beginImuEpoch(
      double trigger_raw_time_seconds,
      double trigger_corrected_time_seconds,
      std::deque<GroupedImuSample>& next_imu_queue) noexcept {
    resetEpochState();
    imu_queue_.swap(next_imu_queue);
    last_raw_imu_time_seconds_ = trigger_raw_time_seconds;
    latest_corrected_imu_time_seconds_ =
        trigger_corrected_time_seconds;
  }

  // Rejects one LiDAR without changing accepted state other than its counter.
  PushResult rejectLidar(
      std::optional<SensorTimeDifferenceWarning> time_warning =
          std::nullopt) noexcept {
    ++counters_.rejected_lidar_frames;
    return makePushResult(
        PushStatus::kRejected, std::nullopt, time_warning);
  }

  // Rejects one IMU without changing accepted state other than its counter.
  PushResult rejectImu() noexcept {
    ++counters_.rejected_imu_samples;
    return makePushResult(PushStatus::kRejected, std::nullopt);
  }

  // Builds one push result for the current frontend epoch and counters.
  PushResult makePushResult(
      PushStatus status,
      std::optional<ResetReason> reset_reason,
      std::optional<SensorTimeDifferenceWarning> time_warning =
          std::nullopt) const noexcept {
    return PushResult{
        status, epoch_id_, reset_reason, counters_, time_warning};
  }

  SensorFrontendConfig config_;
  Mid360Preprocessor preprocessor_;
  std::deque<Mid360Frame> lidar_queue_;
  std::deque<GroupedImuSample> imu_queue_;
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
  FrontendCounters counters_{};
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

// Validates the public configuration before allocating private state.
SensorFrontend::SensorFrontend(SensorFrontendConfig config) {
  validateSensorFrontendConfig(config);
  impl_ = std::make_unique<Impl>(std::move(config));
}

// Releases all exclusively owned frontend input and preprocessing state.
SensorFrontend::~SensorFrontend() = default;

// Delegates exclusive raw LiDAR ownership to the private frontend state.
PushResult SensorFrontend::pushLidar(Mid360Frame&& frame) {
  return impl_->pushLidar(std::move(frame));
}

// Delegates one copied raw IMU value to the private time state.
PushResult SensorFrontend::pushImu(ImuSample sample) {
  return impl_->pushImu(std::move(sample));
}

// Performs one non-blocking preprocessing or grouping attempt.
MeasurementResult SensorFrontend::tryGetMeasurement() {
  return impl_->tryGetMeasurement();
}

// Returns the public epoch and cumulative counters without private storage.
FrontendState SensorFrontend::state() const noexcept {
  return impl_->state();
}

#ifdef FAST_LIO_SENSOR_FRONTEND_TESTING
// Copies the task-scoped internal values required by frontend unit tests.
SensorFrontendTestSnapshot SensorFrontendTestAccess::snapshot(
    const SensorFrontend& frontend) {
  const SensorFrontend::Impl& impl = *frontend.impl_;
  std::size_t queued_source_points = 0;
  for (const Mid360Frame& frame : impl.lidar_queue_) {
    queued_source_points += frame.points.size();
  }

  SensorFrontendTestSnapshot snapshot{};
  snapshot.queued_lidar_frames = impl.lidar_queue_.size();
  snapshot.queued_lidar_source_points = queued_source_points;
  snapshot.queued_imu_samples = impl.imu_queue_.size();
  snapshot.has_pending_lidar = impl.pending_lidar_.has_value();
  snapshot.preprocessing_calls = impl.preprocessing_calls_;
  snapshot.last_raw_lidar_time_seconds =
      impl.last_raw_lidar_time_seconds_;
  snapshot.last_raw_imu_time_seconds = impl.last_raw_imu_time_seconds_;
  snapshot.latest_corrected_imu_time_seconds =
      impl.latest_corrected_imu_time_seconds_;
  snapshot.auto_offset_seconds = impl.auto_offset_seconds_;

  if (!impl.lidar_queue_.empty()) {
    snapshot.newest_lidar_raw_time_seconds =
        impl.lidar_queue_.back().timestamp_seconds;
  }
  if (!impl.imu_queue_.empty()) {
    snapshot.oldest_imu = impl.imu_queue_.front();
    snapshot.newest_imu = impl.imu_queue_.back();
  }
  if (impl.pending_lidar_.has_value()) {
    snapshot.pending_source_points =
        impl.pending_lidar_->source_point_count;
    snapshot.pending_output_points =
        impl.pending_lidar_->cloud->size();
  }
  return snapshot;
}

// Copies logical sizes, lifetime maxima, and reusable scratch capacities.
SensorFrontendStorageSnapshot SensorFrontendTestAccess::storageSnapshot(
    const SensorFrontend& frontend) {
  const SensorFrontend::Impl& impl = *frontend.impl_;
  SensorFrontendStorageSnapshot snapshot{};
  snapshot.lidar_frames_including_pending =
      impl.lidar_queue_.size() +
      (impl.pending_lidar_.has_value() ? 1U : 0U);
  snapshot.lidar_source_points_including_pending =
      impl.lidarSourcePointCount();
  snapshot.imu_samples = impl.imu_queue_.size();
  snapshot.pending_lidar_frames =
      impl.pending_lidar_.has_value() ? 1U : 0U;
  snapshot.lidar_frames_high_water_mark =
      impl.lidar_frames_high_water_mark_;
  snapshot.lidar_source_points_high_water_mark =
      impl.lidar_source_points_high_water_mark_;
  snapshot.imu_samples_high_water_mark =
      impl.imu_samples_high_water_mark_;
  snapshot.pending_lidar_frames_high_water_mark =
      impl.pending_lidar_frames_high_water_mark_;
  snapshot.pending_source_points_high_water_mark =
      impl.pending_source_points_high_water_mark_;
  snapshot.pending_output_points_high_water_mark =
      impl.pending_output_points_high_water_mark_;
  if (impl.pending_lidar_.has_value()) {
    snapshot.pending_source_points =
        impl.pending_lidar_->source_point_count;
    snapshot.pending_output_points =
        impl.pending_lidar_->cloud->size();
  }
  snapshot.preprocessing =
      Mid360PreprocessorTestAccess::snapshot(
          impl.preprocessor_);
  return snapshot;
}
#endif

}  // namespace core
}  // namespace fast_lio
