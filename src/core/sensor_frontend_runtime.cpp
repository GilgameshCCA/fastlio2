#include "sensor_frontend_impl.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <utility>
#include <vector>

namespace fast_lio {
namespace core {
namespace {

// Preserved ROS 1 warning threshold; equality remains non-warning.
constexpr double kUnsynchronizedWarningThresholdSeconds = 10.0;

// Returns whether appending a logical size stays within an inclusive limit.
bool fitsInclusiveLimit(
    std::size_t current,
    std::size_t incoming,
    std::size_t limit) noexcept {
  return current <= limit && incoming <= limit - current;
}

}  // namespace

// Extracts at most one raw frame while preserving its capacity reservation.
std::optional<FrontendPreprocessingTask>
SensorFrontend::Impl::preparePreprocessing() {
  if (pending_lidar_.has_value() ||
      in_flight_lidar_.has_value() ||
      lidar_queue_.empty()) {
    return std::nullopt;
  }

  FrontendPreprocessingTask task{
      FrontendPreprocessingToken{
          epoch_id_, next_preprocessing_sequence_++},
      std::move(lidar_queue_.front()),
      lidar_mean_scan_time_seconds_,
      scan_statistics_count_};
  lidar_queue_.pop_front();
  in_flight_lidar_ = InFlightLidar{
      task.token, task.frame.points.size()};
#ifdef FAST_LIO_SENSOR_FRONTEND_TESTING
  recordTestHighWaterMarks();
#endif
  return task;
}

// Runs the sole preprocessing pass without changing epoch-owned input state.
FrontendPreprocessingResult SensorFrontend::Impl::preprocess(
    FrontendPreprocessingTask&& task) {
  auto cloud = std::make_unique<PointCloud>();
  const auto preprocessing_start =
      std::chrono::steady_clock::now();
  preprocessor_.process(task.frame, *cloud);
  const double preprocessing_duration_seconds =
      std::chrono::duration<double>(
          std::chrono::steady_clock::now() -
          preprocessing_start).count();

  double next_mean_scan_time_seconds =
      task.mean_scan_time_seconds;
  std::size_t next_scan_statistics_count =
      task.scan_statistics_count;
  double scan_duration_seconds =
      next_mean_scan_time_seconds;
  if (cloud->size() > 1) {
    const double measured_duration_seconds =
        static_cast<double>(
            cloud->points.back().curvature) /
        1000.0;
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
#ifdef FAST_LIO_SENSOR_FRONTEND_TESTING
  ++preprocessing_calls_;
#endif
  return FrontendPreprocessingResult{
      task.token,
      task.frame.timestamp_seconds,
      task.frame.timestamp_seconds + scan_duration_seconds,
      task.frame.points.size(),
      preprocessing_duration_seconds,
      next_mean_scan_time_seconds,
      next_scan_statistics_count,
      std::move(cloud)};
}

// Commits only a candidate still owned by the current epoch and sequence.
FrontendPreprocessingCommitStatus
SensorFrontend::Impl::commitPreprocessing(
    FrontendPreprocessingResult&& result) {
  if (!in_flight_lidar_.has_value() ||
      in_flight_lidar_->token.epoch_id !=
          result.token.epoch_id ||
      in_flight_lidar_->token.sequence !=
          result.token.sequence ||
      epoch_id_ != result.token.epoch_id ||
      pending_lidar_.has_value()) {
    return FrontendPreprocessingCommitStatus::kDiscarded;
  }

  pending_lidar_.emplace(PendingLidar{
      result.begin_time_seconds,
      result.end_time_seconds,
      result.source_point_count,
      result.preprocessing_duration_seconds,
      std::move(result.cloud)});
  in_flight_lidar_.reset();
  lidar_mean_scan_time_seconds_ =
      result.next_mean_scan_time_seconds;
  scan_statistics_count_ =
      result.next_scan_statistics_count;
#ifdef FAST_LIO_SENSOR_FRONTEND_TESTING
  recordTestHighWaterMarks();
#endif
  return FrontendPreprocessingCommitStatus::kCommitted;
}

// Transfers at most one complete group from an already processed scan.
MeasurementResult
SensorFrontend::Impl::tryGetReadyMeasurement() {
  if (!pending_lidar_.has_value() ||
      imu_queue_.empty() ||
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
         imu_queue_[grouped_imu_count]
                 .corrected_timestamp_seconds <=
             pending_lidar_->end_time_seconds) {
    ++grouped_imu_count;
  }

  std::vector<GroupedImuSample> grouped_imu;
  grouped_imu.reserve(grouped_imu_count);
  for (std::size_t index = 0;
       index < grouped_imu_count;
       ++index) {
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
  result.measurement->lidar =
      std::move(pending_lidar_->cloud);
  for (std::size_t index = 0;
       index < grouped_imu_count;
       ++index) {
    imu_queue_.pop_front();
  }
  last_successfully_removed_group_end_time_seconds_ =
      pending_lidar_->end_time_seconds;
  pending_lidar_.reset();
  return result;
}

// Preserves the public synchronous preprocess-then-group behavior.
MeasurementResult SensorFrontend::Impl::tryGetMeasurement() {
  std::optional<FrontendPreprocessingTask> task =
      preparePreprocessing();
  if (task.has_value()) {
    FrontendPreprocessingResult result =
        preprocess(std::move(*task));
    commitPreprocessing(std::move(result));
  }
  return tryGetReadyMeasurement();
}

// Returns whether this LiDAR frame establishes the automatic time domain.
bool SensorFrontend::Impl::shouldEstablishSelfSync(
    double lidar_raw_time_seconds) const noexcept {
  return config_.self_sync_enabled &&
      !auto_offset_seconds_.has_value() &&
      latest_corrected_imu_time_seconds_.has_value() &&
      std::abs(
          lidar_raw_time_seconds -
          *latest_corrected_imu_time_seconds_) > 1.0;
}

// Returns the exact values for the preserved >10 s ROS warning trigger.
std::optional<SensorTimeDifferenceWarning>
SensorFrontend::Impl::sensorTimeDifferenceWarning(
    double lidar_raw_time_seconds) const noexcept {
  const bool has_lidar =
      pending_lidar_.has_value() ||
      in_flight_lidar_.has_value() ||
      !lidar_queue_.empty();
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
double SensorFrontend::Impl::correctImuTime(
    double raw_time_seconds) const noexcept {
  if (auto_offset_seconds_.has_value()) {
    return raw_time_seconds + *auto_offset_seconds_;
  }
  return correctFixedImuTime(raw_time_seconds);
}

// Applies only the configured fixed offset after a non-self-sync transition.
double SensorFrontend::Impl::correctFixedImuTime(
    double raw_time_seconds) const noexcept {
  return raw_time_seconds -
      config_.fixed_lidar_to_imu_offset_seconds;
}

// Returns source points owned by queued, in-flight, and pending LiDAR.
std::size_t
SensorFrontend::Impl::lidarSourcePointCount() const noexcept {
  std::size_t point_count = pending_lidar_.has_value()
      ? pending_lidar_->source_point_count
      : 0;
  if (in_flight_lidar_.has_value()) {
    point_count += in_flight_lidar_->source_point_count;
  }
  for (const Mid360Frame& frame : lidar_queue_) {
    point_count += frame.points.size();
  }
  return point_count;
}

// Returns complete LiDAR ownership slots across every processing stage.
std::size_t
SensorFrontend::Impl::lidarFrameCount() const noexcept {
  return lidar_queue_.size() +
      (in_flight_lidar_.has_value() ? 1U : 0U) +
      (pending_lidar_.has_value() ? 1U : 0U);
}

#ifdef FAST_LIO_SENSOR_FRONTEND_TESTING
// Records lifetime logical maxima after one accepted test-build mutation.
void SensorFrontend::Impl::recordTestHighWaterMarks() noexcept {
  const std::size_t pending_frames =
      pending_lidar_.has_value() ? 1U : 0U;
  lidar_frames_high_water_mark_ = std::max(
      lidar_frames_high_water_mark_,
      lidarFrameCount());
  lidar_source_points_high_water_mark_ = std::max(
      lidar_source_points_high_water_mark_,
      lidarSourcePointCount());
  imu_samples_high_water_mark_ = std::max(
      imu_samples_high_water_mark_,
      imu_queue_.size());
  pending_lidar_frames_high_water_mark_ = std::max(
      pending_lidar_frames_high_water_mark_,
      pending_frames);
  if (!pending_lidar_.has_value()) {
    return;
  }
  pending_source_points_high_water_mark_ = std::max(
      pending_source_points_high_water_mark_,
      pending_lidar_->source_point_count);
  pending_output_points_high_water_mark_ = std::max(
      pending_output_points_high_water_mark_,
      pending_lidar_->cloud->size());
}
#endif

// Finds the smallest complete queued prefix whose eviction admits a frame.
std::optional<std::size_t>
SensorFrontend::Impl::requiredLidarEvictions(
    std::size_t incoming_point_count) const noexcept {
  std::size_t retained_frame_count =
      lidarFrameCount();
  std::size_t retained_point_count =
      lidarSourcePointCount();
  std::size_t eviction_count = 0;

  while (!fitsInclusiveLimit(
             retained_frame_count,
             1,
             config_.max_lidar_frames_including_pending) ||
         !fitsInclusiveLimit(
             retained_point_count,
             incoming_point_count,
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
void SensorFrontend::Impl::
trimObsoleteImuAfterLidarEviction() noexcept {
  if (!last_successfully_removed_group_end_time_seconds_
           .has_value()) {
    return;
  }
  while (!imu_queue_.empty() &&
         imu_queue_.front().corrected_timestamp_seconds <=
             *last_successfully_removed_group_end_time_seconds_) {
    imu_queue_.pop_front();
  }
}

// Clears all epoch-local input, scan, anchor, and clock-domain state.
void SensorFrontend::Impl::resetEpochState() noexcept {
  lidar_queue_.clear();
  imu_queue_.clear();
  in_flight_lidar_.reset();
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
void SensorFrontend::Impl::beginLidarEpoch(
    double trigger_raw_time_seconds,
    std::optional<double> auto_offset_seconds,
    std::deque<Mid360Frame>& next_lidar_queue) noexcept {
  resetEpochState();
  lidar_queue_.swap(next_lidar_queue);
  last_raw_lidar_time_seconds_ = trigger_raw_time_seconds;
  auto_offset_seconds_ = auto_offset_seconds;
}

// Commits a prepared fixed-domain IMU trigger as a new epoch's first sample.
void SensorFrontend::Impl::beginImuEpoch(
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
PushResult SensorFrontend::Impl::rejectLidar(
    std::optional<SensorTimeDifferenceWarning>
        time_warning) noexcept {
  ++counters_.rejected_lidar_frames;
  return makePushResult(
      PushStatus::kRejected,
      std::nullopt,
      time_warning);
}

// Rejects one IMU without changing accepted state other than its counter.
PushResult SensorFrontend::Impl::rejectImu() noexcept {
  ++counters_.rejected_imu_samples;
  return makePushResult(
      PushStatus::kRejected, std::nullopt);
}

// Builds one push result for the current frontend epoch and counters.
PushResult SensorFrontend::Impl::makePushResult(
    PushStatus status,
    std::optional<ResetReason> reset_reason,
    std::optional<SensorTimeDifferenceWarning>
        time_warning) const noexcept {
  return PushResult{
      status,
      epoch_id_,
      reset_reason,
      counters_,
      time_warning};
}

// Extracts one immediately preceding LiDAR continuity classification.
FrontendContinuityTransition
SensorFrontendRuntimeAccess::extractLidarTransition(
    SensorFrontend& frontend,
    Mid360Frame&& rejected_input) {
  return frontend.impl_->extractLidarTransition(
      std::move(rejected_input));
}

// Extracts one immediately preceding IMU continuity classification.
FrontendContinuityTransition
SensorFrontendRuntimeAccess::extractImuTransition(
    SensorFrontend& frontend) {
  return frontend.impl_->extractImuTransition();
}

// Applies one legal transition trigger to a newly constructed frontend.
void SensorFrontendRuntimeAccess::applySessionBootstrap(
    SensorFrontend& frontend,
    FrontendSessionBootstrap&& bootstrap) {
  frontend.impl_->applySessionBootstrap(
      std::move(bootstrap));
}

// Extracts one raw frame through the source-tree-only runtime contract.
std::optional<FrontendPreprocessingTask>
SensorFrontendRuntimeAccess::prepare(
    SensorFrontend& frontend) {
  return frontend.impl_->preparePreprocessing();
}

// Runs one extracted frame through the existing frontend preprocessor.
FrontendPreprocessingResult
SensorFrontendRuntimeAccess::preprocess(
    SensorFrontend& frontend,
    FrontendPreprocessingTask&& task) {
  return frontend.impl_->preprocess(std::move(task));
}

// Commits a processed candidate only while its extraction token remains valid.
FrontendPreprocessingCommitStatus
SensorFrontendRuntimeAccess::commit(
    SensorFrontend& frontend,
    FrontendPreprocessingResult&& result) {
  return frontend.impl_->commitPreprocessing(
      std::move(result));
}

// Transfers one ready group without invoking preprocessing.
MeasurementResult
SensorFrontendRuntimeAccess::tryGetReadyMeasurement(
    SensorFrontend& frontend) {
  return frontend.impl_->tryGetReadyMeasurement();
}

}  // namespace core
}  // namespace fast_lio
