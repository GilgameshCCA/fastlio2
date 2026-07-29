#include "imu_processor.hpp"

#include <so3_math.h>

#include <algorithm>
#include <cmath>
#include <limits>

namespace fast_lio {
namespace core {
namespace {

constexpr double kGravityMetresPerSecondSquared = 9.81;
constexpr int kPredictionIterationLimit = 4;
constexpr double kMaximumImuPointCoordinate =
    static_cast<double>(std::numeric_limits<float>::max());

// Orders points by the existing curvature-based millisecond offset key.
bool earlierPointTime(const ImuPoint& left, const ImuPoint& right) {
  return left.curvature < right.curvature;
}

// Converts one fixed three-component record back to an Eigen vector.
Eigen::Vector3d vectorFromArray(const std::array<double, 3>& values) {
  return Eigen::Vector3d(values[0], values[1], values[2]);
}

// Converts one row-major fixed rotation record back to an Eigen matrix.
Eigen::Matrix3d matrixFromRowMajor(
    const std::array<double, 9>& values) {
  Eigen::Matrix3d matrix;
  matrix <<
      values[0], values[1], values[2],
      values[3], values[4], values[5],
      values[6], values[7], values[8];
  return matrix;
}

// Reads the corrected grouping-clock timestamp used by the old IMU formulas.
double correctedTimestamp(const GroupedImuSample& sample) {
  return sample.corrected_timestamp_seconds;
}

// Reports whether all state-manifold values used after prediction are finite.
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

// Reports whether one candidate filter has finite complete X/P values.
bool filterValuesAreFinite(const ImuFilter& filter) {
  return filterStateIsFinite(filter.get_x()) &&
      filter.get_P().allFinite();
}

// Seeds a prediction-only candidate without copying IKFoM callback pointers.
void initializePredictionCandidate(
    const ImuFilter& source,
    ImuFilter& candidate) {
  double limits[state_ikfom::DOF];
  std::fill(std::begin(limits), std::end(limits), 0.001);
  candidate.init_dyn_runtime_share(
      get_f,
      df_dx,
      df_dw,
      kPredictionIterationLimit,
      limits);
  state_ikfom state = source.get_x();
  ImuFilter::cov covariance = source.get_P();
  candidate.change_x(state);
  candidate.change_P(covariance);
}

}  // namespace

// Constructs the deterministic process-first state required by D2-6.
ImuProcessor::ImuProcessor()
    : process_noise_(process_noise_cov()),
      accelerometer_covariance_(0.1, 0.1, 0.1),
      gyroscope_covariance_(0.1, 0.1, 0.1),
      configured_accelerometer_covariance_(0.1, 0.1, 0.1),
      configured_gyroscope_covariance_(0.1, 0.1, 0.1),
      gyroscope_bias_covariance_(0.0001, 0.0001, 0.0001),
      accelerometer_bias_covariance_(0.0001, 0.0001, 0.0001),
      last_imu_(std::nullopt),
      lidar_rotation_wrt_imu_(Eigen::Matrix3d::Identity()),
      lidar_translation_wrt_imu_(Eigen::Vector3d::Zero()),
      mean_acceleration_(0.0, 0.0, -1.0),
      mean_angular_velocity_(Eigen::Vector3d::Zero()),
      last_angular_velocity_(Eigen::Vector3d::Zero()),
      last_scaled_acceleration_(Eigen::Vector3d::Zero()),
      first_lidar_time_seconds_(0.0),
      last_lidar_end_time_seconds_(std::nullopt),
      initialization_sample_count_(1),
      needs_initialization_(true) {}

// Releases processor-owned storage.
ImuProcessor::~ImuProcessor() = default;

// Sets both components of the LiDAR-to-IMU extrinsic.
void ImuProcessor::setExtrinsic(
    const Eigen::Vector3d& translation,
    const Eigen::Matrix3d& rotation) {
  lidar_translation_wrt_imu_ = translation;
  lidar_rotation_wrt_imu_ = rotation;
}

// Sets translation while preserving the old identity-rotation overload.
void ImuProcessor::setExtrinsic(const Eigen::Vector3d& translation) {
  lidar_translation_wrt_imu_ = translation;
  lidar_rotation_wrt_imu_.setIdentity();
}

// Extracts the old translation and rotation blocks from a homogeneous matrix.
void ImuProcessor::setExtrinsic(const Eigen::Matrix4d& transform) {
  lidar_translation_wrt_imu_ = transform.block<3, 1>(0, 3);
  lidar_rotation_wrt_imu_ = transform.block<3, 3>(0, 0);
}

// Stores the coordinator's first LiDAR reference without starting processing.
void ImuProcessor::setFirstLidarTime(double timestamp_seconds) {
  first_lidar_time_seconds_ = timestamp_seconds;
}

// Stores the configured gyroscope covariance vector.
void ImuProcessor::setGyroscopeCovariance(
    const Eigen::Vector3d& covariance) {
  configured_gyroscope_covariance_ = covariance;
}

// Stores the configured accelerometer covariance vector.
void ImuProcessor::setAccelerometerCovariance(
    const Eigen::Vector3d& covariance) {
  configured_accelerometer_covariance_ = covariance;
}

// Stores the gyroscope-bias covariance vector.
void ImuProcessor::setGyroscopeBiasCovariance(
    const Eigen::Vector3d& covariance) {
  gyroscope_bias_covariance_ = covariance;
}

// Stores the accelerometer-bias covariance vector.
void ImuProcessor::setAccelerometerBiasCovariance(
    const Eigen::Vector3d& covariance) {
  accelerometer_bias_covariance_ = covariance;
}

// Proves the retained/current samples contain one ordered legal interval.
bool ImuProcessor::canPropagate(
    const MeasurementGroup& measurement) const {
  if (!last_imu_.has_value() ||
      !last_lidar_end_time_seconds_.has_value()) {
    return false;
  }

  const double anchor = *last_lidar_end_time_seconds_;
  double head_time = correctedTimestamp(*last_imu_);
  if (head_time > anchor ||
      anchor > measurement.lidar_end_time_seconds) {
    return false;
  }

  const GroupedImuSample* head = &*last_imu_;
  bool has_valid_interval = false;
  for (const GroupedImuSample& tail : measurement.imu_samples) {
    const double tail_time = correctedTimestamp(tail);
    if (tail_time < head_time ||
        tail_time > measurement.lidar_end_time_seconds) {
      return false;
    }
    if (tail_time >= anchor) {
      Eigen::Vector3d average_angular_velocity;
      average_angular_velocity <<
          0.5 * (
              head->sample.angular_velocity[0] +
              tail.sample.angular_velocity[0]),
          0.5 * (
              head->sample.angular_velocity[1] +
              tail.sample.angular_velocity[1]),
          0.5 * (
              head->sample.angular_velocity[2] +
              tail.sample.angular_velocity[2]);
      Eigen::Vector3d average_acceleration;
      average_acceleration <<
          0.5 * (
              head->sample.linear_acceleration[0] +
              tail.sample.linear_acceleration[0]),
          0.5 * (
              head->sample.linear_acceleration[1] +
              tail.sample.linear_acceleration[1]),
          0.5 * (
              head->sample.linear_acceleration[2] +
              tail.sample.linear_acceleration[2]);
      average_acceleration =
          average_acceleration * kGravityMetresPerSecondSquared /
          mean_acceleration_.norm();
      const double time_step =
          head_time < anchor
              ? tail_time - anchor
              : tail_time - head_time;
      if (!average_angular_velocity.allFinite() ||
          !average_acceleration.allFinite() ||
          !std::isfinite(time_step) ||
          time_step < 0.0) {
        return false;
      }
      has_valid_interval = true;
    }
    head = &tail;
    head_time = tail_time;
  }
  return has_valid_interval;
}

// Preserves old prediction math while committing only one complete candidate.
bool ImuProcessor::propagateAndUndistort(
    const MeasurementGroup& measurement,
    ImuFilter& filter,
    ImuPointCloud& output) {
  const double lidar_begin_time = measurement.lidar_begin_time_seconds;
  const double lidar_end_time = measurement.lidar_end_time_seconds;
  const double imu_end_time =
      correctedTimestamp(measurement.imu_samples.back());

  output_scratch_ = *measurement.lidar;
  std::stable_sort(
      output_scratch_.points.begin(),
      output_scratch_.points.end(),
      earlierPointTime);

  ImuFilter candidate_filter;
  initializePredictionCandidate(filter, candidate_filter);
  state_ikfom imu_state = candidate_filter.get_x();
  Eigen::Matrix<double, 12, 12> candidate_process_noise =
      process_noise_;
  Eigen::Vector3d candidate_last_angular_velocity =
      last_angular_velocity_;
  Eigen::Vector3d candidate_last_scaled_acceleration =
      last_scaled_acceleration_;

  imu_poses_.reserve(measurement.imu_samples.size() + 1);
  imu_poses_.clear();
  imu_poses_.push_back(makeImuPose(
      0.0,
      candidate_last_scaled_acceleration,
      candidate_last_angular_velocity,
      imu_state.vel,
      imu_state.pos,
      imu_state.rot.toRotationMatrix()));

  Eigen::Vector3d average_angular_velocity;
  Eigen::Vector3d average_acceleration;
  Eigen::Vector3d acceleration;
  Eigen::Vector3d velocity;
  Eigen::Vector3d position;
  Eigen::Matrix3d rotation;
  double time_step = 0.0;

  input_ikfom input;
  const GroupedImuSample* head = &*last_imu_;
  bool integrated_interval = false;
  for (const GroupedImuSample& tail : measurement.imu_samples) {
    if (correctedTimestamp(tail) <
        *last_lidar_end_time_seconds_) {
      head = &tail;
      continue;
    }

    average_angular_velocity <<
        0.5 * (
            head->sample.angular_velocity[0] +
            tail.sample.angular_velocity[0]),
        0.5 * (
            head->sample.angular_velocity[1] +
            tail.sample.angular_velocity[1]),
        0.5 * (
            head->sample.angular_velocity[2] +
            tail.sample.angular_velocity[2]);
    average_acceleration <<
        0.5 * (
            head->sample.linear_acceleration[0] +
            tail.sample.linear_acceleration[0]),
        0.5 * (
            head->sample.linear_acceleration[1] +
            tail.sample.linear_acceleration[1]),
        0.5 * (
            head->sample.linear_acceleration[2] +
            tail.sample.linear_acceleration[2]);

    average_acceleration =
        average_acceleration * kGravityMetresPerSecondSquared /
        mean_acceleration_.norm();

    if (correctedTimestamp(*head) <
        *last_lidar_end_time_seconds_) {
      time_step =
          correctedTimestamp(tail) -
          *last_lidar_end_time_seconds_;
    } else {
      time_step =
          correctedTimestamp(tail) - correctedTimestamp(*head);
    }

    input.acc = average_acceleration;
    input.gyro = average_angular_velocity;
    candidate_process_noise.block<3, 3>(0, 0).diagonal() =
        gyroscope_covariance_;
    candidate_process_noise.block<3, 3>(3, 3).diagonal() =
        accelerometer_covariance_;
    candidate_process_noise.block<3, 3>(6, 6).diagonal() =
        gyroscope_bias_covariance_;
    candidate_process_noise.block<3, 3>(9, 9).diagonal() =
        accelerometer_bias_covariance_;
    candidate_filter.predict(
        time_step, candidate_process_noise, input);
    if (!filterValuesAreFinite(candidate_filter)) {
      return false;
    }

    imu_state = candidate_filter.get_x();
    candidate_last_angular_velocity =
        average_angular_velocity - imu_state.bg;
    candidate_last_scaled_acceleration =
        imu_state.rot * (average_acceleration - imu_state.ba);
    for (int index = 0; index < 3; ++index) {
      candidate_last_scaled_acceleration[index] +=
          imu_state.grav[index];
    }
    const double offset_time =
        correctedTimestamp(tail) - lidar_begin_time;
    if (!candidate_last_angular_velocity.allFinite() ||
        !candidate_last_scaled_acceleration.allFinite() ||
        !std::isfinite(offset_time)) {
      return false;
    }
    imu_poses_.push_back(makeImuPose(
        offset_time,
        candidate_last_scaled_acceleration,
        candidate_last_angular_velocity,
        imu_state.vel,
        imu_state.pos,
        imu_state.rot.toRotationMatrix()));
    integrated_interval = true;
    head = &tail;
  }
  if (!integrated_interval) {
    return false;
  }

  const double direction = lidar_end_time > imu_end_time ? 1.0 : -1.0;
  time_step = direction * (lidar_end_time - imu_end_time);
  candidate_filter.predict(
      time_step, candidate_process_noise, input);
  if (!filterValuesAreFinite(candidate_filter)) {
    return false;
  }

  imu_state = candidate_filter.get_x();

  if (!output_scratch_.points.empty()) {
    auto point = output_scratch_.points.end() - 1;
    for (auto pose = imu_poses_.end() - 1;
         pose != imu_poses_.begin();
         --pose) {
      const auto pose_head = pose - 1;
      const auto pose_tail = pose;
      rotation = matrixFromRowMajor(
          pose_head->rotation_row_major);
      velocity = vectorFromArray(pose_head->velocity);
      position = vectorFromArray(pose_head->position);
      acceleration = vectorFromArray(pose_tail->acceleration);
      average_angular_velocity =
          vectorFromArray(pose_tail->angular_velocity);

      for (;
           point->curvature / 1000.0 >
               pose_head->offset_time_seconds;
           --point) {
        time_step =
            point->curvature / 1000.0 -
            pose_head->offset_time_seconds;

        const Eigen::Matrix3d point_rotation(
            rotation * Exp(average_angular_velocity, time_step));
        const Eigen::Vector3d input_point(
            point->x, point->y, point->z);
        const Eigen::Vector3d translation(
            position + velocity * time_step +
            0.5 * acceleration * time_step * time_step -
            imu_state.pos);
        const Eigen::Vector3d compensated =
            imu_state.offset_R_L_I.conjugate() *
            (imu_state.rot.conjugate() *
                 (point_rotation *
                      (imu_state.offset_R_L_I * input_point +
                       imu_state.offset_T_L_I) +
                  translation) -
             imu_state.offset_T_L_I);
        if (!compensated.allFinite() ||
            (compensated.array().abs() >
             kMaximumImuPointCoordinate).any()) {
          return false;
        }

        point->x = static_cast<float>(compensated(0));
        point->y = static_cast<float>(compensated(1));
        point->z = static_cast<float>(compensated(2));

        if (point == output_scratch_.points.begin()) {
          break;
        }
      }
    }
  }

  output = output_scratch_;
  state_ikfom committed_state = candidate_filter.get_x();
  ImuFilter::cov committed_covariance = candidate_filter.get_P();
  filter.change_x(committed_state);
  filter.change_P(committed_covariance);
  process_noise_ = candidate_process_noise;
  last_angular_velocity_ = candidate_last_angular_velocity;
  last_scaled_acceleration_ = candidate_last_scaled_acceleration;
  last_imu_ = measurement.imu_samples.back();
  last_lidar_end_time_seconds_ = lidar_end_time;
  return true;
}

// Runs one validated initialization or transactional propagation branch.
ImuProcessResult ImuProcessor::process(
    const MeasurementGroup& measurement,
    ImuFilter& filter,
    ImuPointCloud& output) {
  if (!canProcess(measurement, filter)) {
    return {ImuProcessStatus::kFault, std::nullopt};
  }

  if (needs_initialization_) {
    if (!initialize(measurement, filter)) {
      return {ImuProcessStatus::kFault, std::nullopt};
    }
    return {
        ImuProcessStatus::kInitializing,
        std::nullopt,
        !needs_initialization_};
  }
  if (!last_imu_.has_value() ||
      !last_lidar_end_time_seconds_.has_value()) {
    return {ImuProcessStatus::kFault, std::nullopt};
  }
  if (!canPropagate(measurement) ||
      !propagateAndUndistort(measurement, filter, output)) {
    return {ImuProcessStatus::kFault, std::nullopt};
  }
  return {
      ImuProcessStatus::kPropagatedToEnd,
      measurement.lidar_end_time_seconds};
}

}  // namespace core
}  // namespace fast_lio
