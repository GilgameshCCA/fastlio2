#include "sensor_frontend_impl.hpp"

#include "fast_lio_config_validation.hpp"

#include <cmath>
#include <deque>
#include <optional>
#include <stdexcept>
#include <utility>

namespace fast_lio {
namespace core {
namespace {

// Returns whether every source-clock and payload field of one IMU is finite.
bool isFiniteImuSample(const ImuSample& sample) noexcept {
  if (!std::isfinite(sample.raw_timestamp_seconds)) {
    return false;
  }
  for (const double value : sample.specific_force_g) {
    if (!std::isfinite(value)) {
      return false;
    }
  }
  for (const double value :
       sample.angular_velocity_rad_per_second) {
    if (!std::isfinite(value)) {
      return false;
    }
  }
  return true;
}

// Maps one frontend epoch reason to its runtime continuity classification.
FrontendContinuityCause continuityCause(ResetReason reason) noexcept {
  switch (reason) {
    case ResetReason::kLidarRawTimeRollback:
      return FrontendContinuityCause::kLidarRawTimeRollback;
    case ResetReason::kImuRawTimeRollback:
      return FrontendContinuityCause::kImuRawTimeRollback;
    case ResetReason::kImuRawTimeGap:
      return FrontendContinuityCause::kImuRawTimeGap;
    case ResetReason::kImuCapacity:
      return FrontendContinuityCause::kImuCapacity;
    case ResetReason::kSelfSyncEstablished:
      return FrontendContinuityCause::kSelfSyncEstablished;
  }
  return FrontendContinuityCause::kInputRejected;
}

}  // namespace

namespace detail {

// Rejects invalid frontend preprocessing, clock, or capacity values.
void validateSensorFrontendConfig(
    const SensorFrontendConfig& config) {
  validateMid360PreprocessorConfig(config.preprocessing);
  if (!std::isfinite(config.fixed_lidar_to_imu_offset_seconds)) {
    throw std::invalid_argument(
        "fixed LiDAR-to-IMU time offset must be finite");
  }
  if (config.max_lidar_frames_including_pending == 0 ||
      config.max_points_per_frame == 0 ||
      config.max_points_including_pending == 0 ||
      config.max_imu_samples == 0) {
    throw std::invalid_argument(
        "sensor frontend capacities must be positive");
  }
}

}  // namespace detail

// Takes ownership of validated configuration and constructs preprocessing.
SensorFrontend::Impl::Impl(SensorFrontendConfig config)
    : config_(std::move(config)),
      preprocessor_(config_.preprocessing) {}

// Validates and moves one frame under rollback, self-sync, and capacity.
PushResult SensorFrontend::Impl::pushLidar(Mid360Frame&& frame) {
  last_continuity_cause_ = FrontendContinuityCause::kNone;
  const double raw_time = frame.timestamp_seconds;
  const std::size_t source_point_count = frame.points.size();
  if (!std::isfinite(raw_time) ||
      source_point_count > config_.max_points_per_frame ||
      source_point_count > config_.max_points_including_pending) {
    last_continuity_cause_ =
        FrontendContinuityCause::kInputRejected;
    return rejectLidar();
  }

  if (last_raw_lidar_time_seconds_.has_value() &&
      raw_time < *last_raw_lidar_time_seconds_) {
    std::deque<Mid360Frame> next_lidar_queue;
    next_lidar_queue.push_back(std::move(frame));
    beginLidarEpoch(
        raw_time, std::nullopt, next_lidar_queue);
    last_continuity_cause_ =
        FrontendContinuityCause::kLidarRawTimeRollback;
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
      last_continuity_cause_ =
          FrontendContinuityCause::kInputRejected;
      return rejectLidar();
    }
    std::deque<Mid360Frame> next_lidar_queue;
    next_lidar_queue.push_back(std::move(frame));
    beginLidarEpoch(
        raw_time, auto_offset, next_lidar_queue);
    last_continuity_cause_ =
        FrontendContinuityCause::kSelfSyncEstablished;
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
    last_continuity_cause_ =
        FrontendContinuityCause::kLidarCapacity;
    return rejectLidar(time_warning);
  }

  lidar_queue_.push_back(std::move(frame));
  for (std::size_t index = 0;
       index < *eviction_count;
       ++index) {
    lidar_queue_.pop_front();
  }
  counters_.evicted_lidar_frames += *eviction_count;
  if (*eviction_count > 0) {
    last_continuity_cause_ =
        FrontendContinuityCause::kLidarEviction;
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
PushResult SensorFrontend::Impl::pushImu(ImuSample sample) {
  last_continuity_cause_ = FrontendContinuityCause::kNone;
  if (!isFiniteImuSample(sample)) {
    last_continuity_cause_ =
        FrontendContinuityCause::kInputRejected;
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
    last_continuity_cause_ =
        FrontendContinuityCause::kInputRejected;
    return rejectImu();
  }

  if (reset_reason.has_value()) {
    std::deque<GroupedImuSample> next_imu_queue;
    next_imu_queue.push_back(
        GroupedImuSample{std::move(sample), corrected_time});
    beginImuEpoch(raw_time, corrected_time, next_imu_queue);
    last_continuity_cause_ =
        continuityCause(*reset_reason);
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

// Moves the current anchored LiDAR transition's sole legal trigger.
FrontendContinuityTransition
SensorFrontend::Impl::extractLidarTransition(
    Mid360Frame&& rejected_input) {
  FrontendContinuityTransition transition{
      last_continuity_cause_, std::nullopt};
  last_continuity_cause_ = FrontendContinuityCause::kNone;
  switch (transition.cause) {
    case FrontendContinuityCause::kLidarRawTimeRollback:
    case FrontendContinuityCause::kLidarEviction:
    case FrontendContinuityCause::kSelfSyncEstablished: {
      if (lidar_queue_.empty()) {
        return transition;
      }
      FrontendSessionBootstrap bootstrap;
      bootstrap.lidar.emplace(
          std::move(lidar_queue_.back()));
      lidar_queue_.pop_back();
      if (transition.cause ==
          FrontendContinuityCause::kSelfSyncEstablished) {
        bootstrap.auto_offset_seconds =
            auto_offset_seconds_;
      }
      transition.bootstrap.emplace(std::move(bootstrap));
      return transition;
    }
    case FrontendContinuityCause::kLidarCapacity: {
      FrontendSessionBootstrap bootstrap;
      bootstrap.lidar.emplace(std::move(rejected_input));
      transition.bootstrap.emplace(std::move(bootstrap));
      return transition;
    }
    case FrontendContinuityCause::kNone:
    case FrontendContinuityCause::kInputRejected:
    case FrontendContinuityCause::kImuRawTimeRollback:
    case FrontendContinuityCause::kImuRawTimeGap:
    case FrontendContinuityCause::kImuCapacity:
      return transition;
  }
  return transition;
}

// Moves the current anchored IMU transition's sole legal trigger.
FrontendContinuityTransition
SensorFrontend::Impl::extractImuTransition() {
  FrontendContinuityTransition transition{
      last_continuity_cause_, std::nullopt};
  last_continuity_cause_ = FrontendContinuityCause::kNone;
  switch (transition.cause) {
    case FrontendContinuityCause::kImuRawTimeRollback:
    case FrontendContinuityCause::kImuRawTimeGap:
    case FrontendContinuityCause::kImuCapacity: {
      if (imu_queue_.empty()) {
        return transition;
      }
      FrontendSessionBootstrap bootstrap;
      bootstrap.imu.emplace(
          std::move(imu_queue_.back().sample));
      imu_queue_.pop_back();
      transition.bootstrap.emplace(std::move(bootstrap));
      return transition;
    }
    case FrontendContinuityCause::kNone:
    case FrontendContinuityCause::kInputRejected:
    case FrontendContinuityCause::kLidarRawTimeRollback:
    case FrontendContinuityCause::kLidarCapacity:
    case FrontendContinuityCause::kLidarEviction:
    case FrontendContinuityCause::kSelfSyncEstablished:
      return transition;
  }
  return transition;
}

// Applies one extracted trigger and optional self-sync domain to fresh state.
void SensorFrontend::Impl::applySessionBootstrap(
    FrontendSessionBootstrap&& bootstrap) {
  if (bootstrap.lidar.has_value()) {
    const PushResult result =
        pushLidar(std::move(*bootstrap.lidar));
    if (result.status == PushStatus::kRejected) {
      throw std::logic_error(
          "invalid LiDAR session bootstrap");
    }
    auto_offset_seconds_ =
        bootstrap.auto_offset_seconds;
    return;
  }
  if (bootstrap.imu.has_value()) {
    const PushResult result =
        pushImu(std::move(*bootstrap.imu));
    if (result.status == PushStatus::kRejected) {
      throw std::logic_error(
          "invalid IMU session bootstrap");
    }
    return;
  }
  if (bootstrap.auto_offset_seconds.has_value()) {
    throw std::logic_error(
        "self-sync bootstrap has no LiDAR");
  }
}

// Returns the deliberately small public state snapshot by value.
FrontendState SensorFrontend::Impl::state() const noexcept {
  return FrontendState{epoch_id_, counters_};
}

// Validates the public configuration before allocating private state.
SensorFrontend::SensorFrontend(SensorFrontendConfig config) {
  detail::validateSensorFrontendConfig(config);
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

}  // namespace core
}  // namespace fast_lio
