#include "imu_processor.hpp"

#include <algorithm>
#include <cmath>

/**
 * Task-4.2 initialization transaction for the internal ImuProcessor.
 *
 * This translation unit validates one complete candidate before committing
 * processor fields and the caller-owned EKF. It does not implement prediction,
 * point compensation, runtime reset/recovery, coordinator X state, or I/O.
 */

namespace fast_lio {
namespace core {
namespace {

constexpr double kGravityMetresPerSecondSquared = 9.81;
constexpr int kMaximumInitializationCount = 10;

// Reports whether every scalar in one fixed IMU vector is finite.
bool arrayIsFinite(const std::array<double, 3>& values) {
  return std::all_of(
      values.begin(), values.end(),
      [](double value) { return std::isfinite(value); });
}

// Reports whether one grouped IMU value is fully finite.
bool groupedImuIsFinite(const GroupedImuSample& sample) {
  return std::isfinite(sample.sample.raw_timestamp_seconds) &&
      std::isfinite(sample.corrected_timestamp_seconds) &&
      arrayIsFinite(sample.sample.specific_force_g) &&
      arrayIsFinite(
          sample.sample.angular_velocity_rad_per_second);
}

// Reports whether every semantic value in one processor input point is finite.
bool pointIsFinite(const ImuPoint& point) {
  return std::isfinite(point.x) &&
      std::isfinite(point.y) &&
      std::isfinite(point.z) &&
      std::isfinite(point.intensity) &&
      std::isfinite(point.normal_x) &&
      std::isfinite(point.normal_y) &&
      std::isfinite(point.normal_z) &&
      std::isfinite(point.curvature);
}

// Reports whether point values and floating PCL metadata are finite.
bool pointCloudIsFinite(const ImuPointCloud& cloud) {
  return cloud.sensor_origin_.allFinite() &&
      cloud.sensor_orientation_.coeffs().allFinite() &&
      std::all_of(
          cloud.points.begin(), cloud.points.end(), pointIsFinite);
}

// Reports whether one configured covariance vector is finite and nonnegative.
bool covarianceIsValid(const Eigen::Vector3d& covariance) {
  return covariance.allFinite() &&
      (covariance.array() >= 0.0).all();
}

// Reports whether all state-manifold values used by this processor are finite.
bool filterStateIsFinite(const state_ikfom& state) {
  if (!state.rot.toRotationMatrix().allFinite() ||
      !state.offset_R_L_I.toRotationMatrix().allFinite()) {
    return false;
  }
  for (int index = 0; index < 3; ++index) {
    if (!std::isfinite(state.pos[index]) ||
        !std::isfinite(state.offset_T_L_I[index]) ||
        !std::isfinite(state.vel[index]) ||
        !std::isfinite(state.bg[index]) ||
        !std::isfinite(state.ba[index]) ||
        !std::isfinite(state.grav[index])) {
      return false;
    }
  }
  return true;
}

// Reports whether one internal pose record contains only finite values.
bool imuPoseIsFinite(const ImuPose& pose) {
  const auto finite_range = [](const auto& values) {
    return std::all_of(
        values.begin(), values.end(),
        [](double value) { return std::isfinite(value); });
  };
  return std::isfinite(pose.offset_time_seconds) &&
      finite_range(pose.acceleration) &&
      finite_range(pose.angular_velocity) &&
      finite_range(pose.velocity) &&
      finite_range(pose.position) &&
      finite_range(pose.rotation_row_major);
}

// Reports whether the transfer object is valid for task-4.2 processing.
bool measurementIsValid(const MeasurementGroup& measurement) {
  if (measurement.lidar == nullptr ||
      measurement.imu_samples.empty() ||
      !std::isfinite(measurement.lidar_begin_time_seconds) ||
      !std::isfinite(measurement.lidar_end_time_seconds) ||
      measurement.lidar_begin_time_seconds >
          measurement.lidar_end_time_seconds) {
    return false;
  }
  return pointCloudIsFinite(*measurement.lidar) &&
      std::all_of(
          measurement.imu_samples.begin(),
          measurement.imu_samples.end(),
          groupedImuIsFinite);
}

}  // namespace

// Checks every task-4.2 value that can fail before state mutation.
bool ImuProcessor::canProcess(
    const MeasurementGroup& measurement,
    const ImuFilter& filter) const {
  if (!measurementIsValid(measurement) ||
      !process_noise_.allFinite() ||
      !covarianceIsValid(accelerometer_covariance_) ||
      !covarianceIsValid(gyroscope_covariance_) ||
      !covarianceIsValid(configured_accelerometer_covariance_) ||
      !covarianceIsValid(configured_gyroscope_covariance_) ||
      !covarianceIsValid(gyroscope_bias_covariance_) ||
      !covarianceIsValid(accelerometer_bias_covariance_) ||
      !lidar_rotation_wrt_imu_.allFinite() ||
      !lidar_translation_wrt_imu_.allFinite() ||
      !mean_acceleration_.allFinite() ||
      !std::isfinite(mean_acceleration_.norm()) ||
      mean_acceleration_.norm() <= 0.0 ||
      !mean_angular_velocity_.allFinite() ||
      !last_angular_velocity_.allFinite() ||
      !last_scaled_acceleration_.allFinite() ||
      initialization_sample_count_ < 1 ||
      !filterStateIsFinite(filter.get_x()) ||
      !filter.get_P().allFinite()) {
    return false;
  }

  if (last_imu_.has_value() !=
      last_lidar_end_time_seconds_.has_value()) {
    return false;
  }
  if (!needs_initialization_ && !last_imu_.has_value()) {
    return false;
  }
  if (last_imu_.has_value() &&
      !groupedImuIsFinite(*last_imu_)) {
    return false;
  }
  if (last_lidar_end_time_seconds_.has_value() &&
      !std::isfinite(*last_lidar_end_time_seconds_)) {
    return false;
  }
  return std::all_of(
      imu_poses_.begin(), imu_poses_.end(), imuPoseIsFinite);
}

// Computes the old initialization formulas, validates them, then commits once.
bool ImuProcessor::initialize(
    const MeasurementGroup& measurement,
    ImuFilter& filter) {
  Eigen::Vector3d candidate_mean_acceleration = mean_acceleration_;
  Eigen::Vector3d candidate_mean_angular_velocity =
      mean_angular_velocity_;
  Eigen::Vector3d candidate_accelerometer_covariance =
      accelerometer_covariance_;
  Eigen::Vector3d candidate_gyroscope_covariance =
      gyroscope_covariance_;
  int candidate_sample_count = initialization_sample_count_;

  if (!last_imu_.has_value()) {
    candidate_sample_count = 1;
    const auto& acceleration =
        measurement.imu_samples.front().sample.specific_force_g;
    const auto& angular_velocity =
        measurement.imu_samples.front()
            .sample.angular_velocity_rad_per_second;
    candidate_mean_acceleration <<
        acceleration[0], acceleration[1], acceleration[2];
    candidate_mean_angular_velocity <<
        angular_velocity[0], angular_velocity[1], angular_velocity[2];
  }

  Eigen::Vector3d current_acceleration;
  Eigen::Vector3d current_angular_velocity;
  for (const GroupedImuSample& grouped : measurement.imu_samples) {
    const auto& acceleration = grouped.sample.specific_force_g;
    const auto& angular_velocity =
        grouped.sample.angular_velocity_rad_per_second;
    current_acceleration <<
        acceleration[0], acceleration[1], acceleration[2];
    current_angular_velocity <<
        angular_velocity[0], angular_velocity[1], angular_velocity[2];

    candidate_mean_acceleration +=
        (current_acceleration - candidate_mean_acceleration) /
        candidate_sample_count;
    candidate_mean_angular_velocity +=
        (current_angular_velocity - candidate_mean_angular_velocity) /
        candidate_sample_count;

    candidate_accelerometer_covariance =
        candidate_accelerometer_covariance *
            (candidate_sample_count - 1.0) / candidate_sample_count +
        (current_acceleration - candidate_mean_acceleration)
                .cwiseProduct(
                    current_acceleration - candidate_mean_acceleration) *
            (candidate_sample_count - 1.0) /
            (candidate_sample_count * candidate_sample_count);
    candidate_gyroscope_covariance =
        candidate_gyroscope_covariance *
            (candidate_sample_count - 1.0) / candidate_sample_count +
        (current_angular_velocity - candidate_mean_angular_velocity)
                .cwiseProduct(
                    current_angular_velocity -
                    candidate_mean_angular_velocity) *
            (candidate_sample_count - 1.0) /
            (candidate_sample_count * candidate_sample_count);

    ++candidate_sample_count;
  }

  const double mean_acceleration_norm =
      candidate_mean_acceleration.norm();
  if (!candidate_mean_acceleration.allFinite() ||
      !candidate_mean_angular_velocity.allFinite() ||
      !covarianceIsValid(candidate_accelerometer_covariance) ||
      !covarianceIsValid(candidate_gyroscope_covariance) ||
      !std::isfinite(mean_acceleration_norm) ||
      mean_acceleration_norm <= 0.0) {
    return false;
  }
  const Eigen::Vector3d candidate_gravity =
      -candidate_mean_acceleration / mean_acceleration_norm *
      kGravityMetresPerSecondSquared;
  if (!candidate_gravity.allFinite()) {
    return false;
  }

  state_ikfom candidate_state = filter.get_x();
  candidate_state.grav = S2(candidate_gravity);
  candidate_state.bg = candidate_mean_angular_velocity;
  candidate_state.offset_T_L_I = lidar_translation_wrt_imu_;
  candidate_state.offset_R_L_I = lidar_rotation_wrt_imu_;

  ImuFilter::cov candidate_filter_covariance = filter.get_P();
  candidate_filter_covariance.setIdentity();
  candidate_filter_covariance(6, 6) =
      candidate_filter_covariance(7, 7) =
          candidate_filter_covariance(8, 8) = 0.00001;
  candidate_filter_covariance(9, 9) =
      candidate_filter_covariance(10, 10) =
          candidate_filter_covariance(11, 11) = 0.00001;
  candidate_filter_covariance(15, 15) =
      candidate_filter_covariance(16, 16) =
          candidate_filter_covariance(17, 17) = 0.0001;
  candidate_filter_covariance(18, 18) =
      candidate_filter_covariance(19, 19) =
          candidate_filter_covariance(20, 20) = 0.001;
  candidate_filter_covariance(21, 21) =
      candidate_filter_covariance(22, 22) = 0.00001;

  if (!filterStateIsFinite(candidate_state) ||
      !candidate_filter_covariance.allFinite()) {
    return false;
  }

  const bool candidate_needs_initialization =
      candidate_sample_count <= kMaximumInitializationCount;
  const Eigen::Vector3d candidate_active_accelerometer_covariance =
      candidate_needs_initialization
          ? candidate_accelerometer_covariance
          : configured_accelerometer_covariance_;
  const Eigen::Vector3d candidate_active_gyroscope_covariance =
      candidate_needs_initialization
          ? candidate_gyroscope_covariance
          : configured_gyroscope_covariance_;

  filter.change_x(candidate_state);
  filter.change_P(candidate_filter_covariance);
  mean_acceleration_ = candidate_mean_acceleration;
  mean_angular_velocity_ = candidate_mean_angular_velocity;
  accelerometer_covariance_ =
      candidate_active_accelerometer_covariance;
  gyroscope_covariance_ =
      candidate_active_gyroscope_covariance;
  initialization_sample_count_ = candidate_sample_count;
  last_imu_ = measurement.imu_samples.back();
  last_lidar_end_time_seconds_ =
      measurement.lidar_end_time_seconds;
  needs_initialization_ = candidate_needs_initialization;
  return true;
}

}  // namespace core
}  // namespace fast_lio
