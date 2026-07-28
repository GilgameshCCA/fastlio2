/**
 * Unique private bridge to the old ROS node implementation and its globals.
 *
 * Usage example (inside a public test wrapper only):
 *   internal::LegacyFrontendBridge bridge;
 *   bridge.pushImu(sample);
 *
 * The old headers define globals and the node implementation owns additional
 * globals, so each test executable must compile this bridge exactly once.
 * Both opaque facades are co-located here to invoke the real callbacks,
 * sync_packages(), ImuProcess, and IKFoM without extern declarations or
 * algorithm copies. External code may use only the two narrow bridge APIs.
 *
 * Production code must not link this module, depend on legacy globals, or use
 * either facade to modify another module's state.
 */
#include "legacy_sensor_frontend_legacy_bridge.hpp"

#define main fast_lio_legacy_mapping_main
#include "../src/laserMapping.cpp"
#undef main

#include <algorithm>
#include <cmath>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <string>

namespace fast_lio {
namespace test {
namespace {

using LegacyFilter =
    esekfom::esekf<state_ikfom, 12, input_ikfom>;

// Copies all fixture-defined values from one ROS IMU message.
LegacyImuObservation copyImu(
    const sensor_msgs::Imu::ConstPtr& imu) {
  LegacyImuObservation observation;
  observation.timestamp_seconds = imu->header.stamp.toSec();
  observation.linear_acceleration = {
      imu->linear_acceleration.x,
      imu->linear_acceleration.y,
      imu->linear_acceleration.z};
  observation.angular_velocity = {
      imu->angular_velocity.x,
      imu->angular_velocity.y,
      imu->angular_velocity.z};
  return observation;
}

// Copies all semantic fields and metadata from one PCL point cloud.
LegacyPointCloudObservation copyCloud(const PointCloudXYZI& cloud) {
  LegacyPointCloudObservation observation;
  observation.header_sequence = cloud.header.seq;
  observation.header_stamp = cloud.header.stamp;
  observation.header_frame_id = cloud.header.frame_id;
  observation.width = cloud.width;
  observation.height = cloud.height;
  observation.is_dense = cloud.is_dense;
  for (int index = 0; index < 4; ++index) {
    observation.sensor_origin[static_cast<std::size_t>(index)] =
        cloud.sensor_origin_[index];
  }
  observation.sensor_orientation_xyzw = {
      cloud.sensor_orientation_.x(),
      cloud.sensor_orientation_.y(),
      cloud.sensor_orientation_.z(),
      cloud.sensor_orientation_.w()};
  observation.points.reserve(cloud.points.size());
  for (const PointType& point : cloud.points) {
    observation.points.push_back(LegacyPointObservation{
        point.x,
        point.y,
        point.z,
        point.intensity,
        point.normal_x,
        point.normal_y,
        point.normal_z,
        point.curvature});
  }
  return observation;
}

// Converts a fixed three-component protocol vector to the legacy Eigen type.
V3D makeVector(const std::array<double, 3>& values) {
  return V3D(values[0], values[1], values[2]);
}

// Converts a row-major protocol rotation matrix to the legacy Eigen type.
M3D makeMatrix(const std::array<double, 9>& values) {
  M3D matrix;
  for (int row = 0; row < 3; ++row) {
    for (int column = 0; column < 3; ++column) {
      matrix(row, column) =
          values[static_cast<std::size_t>(row * 3 + column)];
    }
  }
  return matrix;
}

// Reports whether a protocol rotation is finite and a proper rotation.
bool isProperRotation(const M3D& rotation) {
  return rotation.allFinite() &&
      (rotation.transpose() * rotation)
          .isApprox(M3D::Identity(), 1e-12) &&
      std::abs(rotation.determinant() - 1.0) <= 1e-12;
}

// Rejects a false fixture precondition with a generation-specific error.
void requireFixture(bool condition, const std::string& message) {
  if (!condition) {
    throw std::invalid_argument(message);
  }
}

// Reports whether all elements of one fixed double array are finite.
template <std::size_t Size>
bool allFinite(const std::array<double, Size>& values) {
  return std::all_of(
      values.begin(), values.end(),
      [](double value) { return std::isfinite(value); });
}

// Validates fields that a fresh legacy runtime can represent without private access.
void validateConfiguration(
    const LegacyReferenceConfiguration& configuration) {
  requireFixture(
      configuration.capacity.lidar_frames_including_pending == 20 &&
          configuration.capacity.points_per_frame == 80000 &&
          configuration.capacity.total_points_including_pending == 400000 &&
          configuration.capacity.imu_samples == 1000,
      "capacity values differ from the confirmed D2-1 defaults");
  requireFixture(
      !configuration.initial_frontend.lidar_pending &&
          !configuration.initial_frontend.self_sync_established &&
          configuration.initial_frontend.self_sync_offset_seconds == 0.0 &&
          !configuration.initial_frontend.last_lidar_time_valid &&
          configuration.initial_frontend.last_lidar_time_seconds == 0.0 &&
          !configuration.initial_frontend.last_corrected_imu_time_valid &&
          configuration.initial_frontend.last_corrected_imu_time_seconds ==
              0.0 &&
          configuration.initial_frontend.epoch == 0 &&
          configuration.initial_frontend.queued_frame_count == 0 &&
          configuration.initial_frontend.queued_point_count == 0 &&
          configuration.initial_frontend.queued_imu_count == 0 &&
          configuration.initial_frontend.lidar_callback_count == 0 &&
          configuration.initial_frontend.imu_callback_count == 0,
      "initial_frontend is not the representable fresh legacy state");
  requireFixture(
      configuration.initial_processor.fresh_instance &&
          configuration.initial_processor.needs_initialization &&
          configuration.initial_processor.initialization_iteration == 1 &&
          configuration.initial_processor.mean_acceleration ==
              std::array<double, 3>{{0.0, 0.0, -1.0}} &&
          configuration.initial_processor.mean_angular_velocity ==
              std::array<double, 3>{} &&
          configuration.initial_processor.last_angular_velocity ==
              std::array<double, 3>{} &&
          configuration.initial_processor.last_scaled_acceleration ==
              std::array<double, 3>{} &&
          !configuration.initial_processor.previous_imu_valid &&
          !configuration.initial_processor.previous_lidar_end_valid &&
          configuration.initial_processor.pose_count == 0 &&
          !configuration.initial_processor.first_lidar_time_valid &&
          configuration.initial_processor.first_lidar_time_seconds == 0.0,
      "initial_processor must describe a fresh legacy object");
  requireFixture(
      configuration.initial_coordinator.first_scan &&
          !configuration.initial_coordinator.first_lidar_time_valid &&
          configuration.initial_coordinator.first_lidar_time_seconds == 0.0 &&
          configuration.initial_coordinator.processor_call_count == 0 &&
          !configuration.initial_coordinator.processor_received_group &&
          !configuration.initial_coordinator.fault_latched,
      "initial_coordinator must reproduce production startup");
  requireFixture(
      std::isfinite(configuration.fixed_lidar_to_imu_offset_seconds) &&
          std::isfinite(
              configuration.initial_frontend.self_sync_offset_seconds) &&
          std::isfinite(
              configuration.initial_frontend.last_lidar_time_seconds) &&
          std::isfinite(
              configuration.initial_frontend
                  .last_corrected_imu_time_seconds) &&
          std::isfinite(
              configuration.initial_frontend.lidar_mean_scan_time_seconds) &&
          configuration.initial_frontend.lidar_mean_scan_time_seconds >= 0.0 &&
          configuration.initial_frontend.scan_statistics_count >= 0,
      "frontend configuration must be finite and non-negative");
  requireFixture(
      allFinite(configuration.imu_noise.gyroscope) &&
          allFinite(configuration.imu_noise.accelerometer) &&
          allFinite(configuration.imu_noise.gyroscope_bias) &&
          allFinite(configuration.imu_noise.accelerometer_bias),
      "IMU noise configuration must be finite");
  const auto nonnegative = [](const std::array<double, 3>& values) {
    return std::all_of(
        values.begin(), values.end(),
        [](double value) { return value >= 0.0; });
  };
  requireFixture(
      nonnegative(configuration.imu_noise.gyroscope) &&
          nonnegative(configuration.imu_noise.accelerometer) &&
          nonnegative(configuration.imu_noise.gyroscope_bias) &&
          nonnegative(configuration.imu_noise.accelerometer_bias),
      "IMU noise configuration must be non-negative");
  requireFixture(
      allFinite(configuration.extrinsic_translation) &&
          allFinite(configuration.extrinsic_rotation_row_major) &&
          allFinite(configuration.process_noise_diagonal) &&
          allFinite(configuration.initial_state.position) &&
          allFinite(configuration.initial_state.rotation_row_major) &&
          allFinite(
              configuration.initial_state.extrinsic_rotation_row_major) &&
          allFinite(configuration.initial_state.extrinsic_translation) &&
          allFinite(configuration.initial_state.velocity) &&
          allFinite(configuration.initial_state.gyroscope_bias) &&
          allFinite(configuration.initial_state.accelerometer_bias) &&
          allFinite(configuration.initial_state.gravity) &&
          allFinite(configuration.initial_processor.mean_acceleration) &&
          allFinite(
              configuration.initial_processor.mean_angular_velocity) &&
          allFinite(
              configuration.initial_processor.last_angular_velocity) &&
          allFinite(
              configuration.initial_processor.last_scaled_acceleration) &&
          std::isfinite(
              configuration.initial_processor.first_lidar_time_seconds) &&
          std::isfinite(
              configuration.initial_coordinator.first_lidar_time_seconds) &&
          allFinite(configuration.initial_covariance_diagonal),
      "initial processor and filter values must be finite");
  requireFixture(
      isProperRotation(
          makeMatrix(configuration.extrinsic_rotation_row_major)),
      "processor extrinsic rotation must be proper and orthonormal");
  requireFixture(
      isProperRotation(
          makeMatrix(configuration.initial_state.rotation_row_major)),
      "initial state rotation must be proper and orthonormal");
  requireFixture(
      isProperRotation(makeMatrix(
          configuration.initial_state.extrinsic_rotation_row_major)),
      "initial state extrinsic rotation must be proper and orthonormal");
  requireFixture(
      makeVector(configuration.initial_state.gravity).norm() > 0.0,
      "initial gravity must have nonzero norm");
  requireFixture(
      std::all_of(
          configuration.process_noise_diagonal.begin(),
          configuration.process_noise_diagonal.end(),
          [](double value) { return value >= 0.0; }) &&
          std::all_of(
              configuration.initial_covariance_diagonal.begin(),
              configuration.initial_covariance_diagonal.end(),
              [](double value) { return value >= 0.0; }),
      "process noise and covariance diagonals must be non-negative");
}

// Builds one complete IKFoM state from the implementation-independent fields.
state_ikfom makeInitialState(const LegacyInitialState& input) {
  state_ikfom state;
  state.pos = makeVector(input.position);
  state.rot = SO3(makeMatrix(input.rotation_row_major));
  state.offset_R_L_I =
      SO3(makeMatrix(input.extrinsic_rotation_row_major));
  state.offset_T_L_I = makeVector(input.extrinsic_translation);
  state.vel = makeVector(input.velocity);
  state.bg = makeVector(input.gyroscope_bias);
  state.ba = makeVector(input.accelerometer_bias);
  state.grav = S2(makeVector(input.gravity));
  return state;
}

// Copies one complete IKFoM state and covariance into test-only value types.
LegacyFilterObservation copyFilter(const LegacyFilter& filter) {
  const state_ikfom state = filter.get_x();
  const M3D rotation = state.rot.toRotationMatrix();
  const M3D extrinsic_rotation =
      state.offset_R_L_I.toRotationMatrix();
  const LegacyFilter::cov covariance = filter.get_P();

  LegacyFilterObservation observation;
  for (int index = 0; index < 3; ++index) {
    const std::size_t output_index = static_cast<std::size_t>(index);
    observation.position[output_index] = state.pos[index];
    observation.extrinsic_translation[output_index] =
        state.offset_T_L_I[index];
    observation.velocity[output_index] = state.vel[index];
    observation.gyroscope_bias[output_index] = state.bg[index];
    observation.accelerometer_bias[output_index] = state.ba[index];
    observation.gravity[output_index] = state.grav[index];
  }
  for (int row = 0; row < 3; ++row) {
    for (int column = 0; column < 3; ++column) {
      const std::size_t index =
          static_cast<std::size_t>(row * 3 + column);
      observation.rotation_row_major[index] = rotation(row, column);
      observation.extrinsic_rotation_row_major[index] =
          extrinsic_rotation(row, column);
    }
  }
  for (int row = 0;
       row < static_cast<int>(kLegacyStateCovarianceDimension);
       ++row) {
    for (int column = 0;
         column < static_cast<int>(kLegacyStateCovarianceDimension);
         ++column) {
      const std::size_t index = static_cast<std::size_t>(
          row * static_cast<int>(kLegacyStateCovarianceDimension) +
          column);
      observation.covariance_row_major[index] =
          covariance(row, column);
    }
  }
  return observation;
}

// Converts a coordinator action to a stable diagnostic token.
const char* actionName(LegacyCoordinatorAction action) {
  switch (action) {
    case LegacyCoordinatorAction::kNotReady:
      return "not_ready";
    case LegacyCoordinatorAction::kFirstScanContinue:
      return "first_scan_continue";
    case LegacyCoordinatorAction::kProcessorCalled:
      return "processor_called";
  }
  return "unknown";
}

}  // namespace

namespace internal {

LegacyFrontendBridge::LegacyFrontendBridge() {
  reset();
}

LegacyFrontendBridge::~LegacyFrontendBridge() = default;

void LegacyFrontendBridge::reset() {
  std::lock_guard<std::mutex> lock(mtx_buffer);
  lidar_buffer.clear();
  time_buffer.clear();
  imu_buffer.clear();
  lidar_pushed = false;
  Measures = MeasureGroup();

  time_sync_en = false;
  time_diff_lidar_to_imu = 0.0;
  timediff_lidar_wrt_imu = 0.0;
  timediff_set_flg = false;
  last_timestamp_lidar = 0.0;
  last_timestamp_imu = -1.0;

  lidar_mean_scantime = 0.0;
  lidar_end_time = 0.0;
  scan_num = 0;
  scan_count = 0;
  publish_count = 0;

  p_mid360_preprocessor =
      std::make_unique<core::Mid360Preprocessor>(
          core::Mid360PreprocessorConfig{false, 4, 0.5, 1});
}

void LegacyFrontendBridge::setTimeConfiguration(
    bool self_sync,
    double fixed_offset_seconds) {
  std::lock_guard<std::mutex> lock(mtx_buffer);
  time_sync_en = self_sync;
  time_diff_lidar_to_imu = fixed_offset_seconds;
}

void LegacyFrontendBridge::setPreprocessConfiguration(
    const LegacyPreprocessConfiguration& configuration) {
  p_mid360_preprocessor =
      std::make_unique<core::Mid360Preprocessor>(
          core::Mid360PreprocessorConfig{
              configuration.feature_enabled,
              configuration.scan_lines,
              configuration.blind_metres,
              configuration.point_filter_num});
}

void LegacyFrontendBridge::setScanStatistics(
    double mean_seconds,
    int sample_count) {
  std::lock_guard<std::mutex> lock(mtx_buffer);
  lidar_mean_scantime = mean_seconds;
  scan_num = sample_count;
}

double LegacyFrontendBridge::pushImu(double raw_time_seconds) {
  LegacyRawImuSample sample;
  sample.timestamp_seconds = raw_time_seconds;
  return pushImu(sample);
}

double LegacyFrontendBridge::pushImu(
    const LegacyRawImuSample& sample) {
  sensor_msgs::Imu::Ptr message(new sensor_msgs::Imu());
  message->header.stamp.fromSec(sample.timestamp_seconds);
  message->linear_acceleration.x = sample.linear_acceleration[0];
  message->linear_acceleration.y = sample.linear_acceleration[1];
  message->linear_acceleration.z = sample.linear_acceleration[2];
  message->angular_velocity.x = sample.angular_velocity[0];
  message->angular_velocity.y = sample.angular_velocity[1];
  message->angular_velocity.z = sample.angular_velocity[2];
  imu_cbk(message);

  std::lock_guard<std::mutex> lock(mtx_buffer);
  return imu_buffer.back()->header.stamp.toSec();
}

void LegacyFrontendBridge::pushEmptyLidar(double raw_time_seconds) {
  pushLidar(raw_time_seconds, {});
}

void LegacyFrontendBridge::pushLidar(
    double raw_time_seconds,
    const std::vector<LegacyRawMid360Point>& points) {
  if (points.size() >
      static_cast<std::size_t>(
          std::numeric_limits<std::uint32_t>::max())) {
    throw std::invalid_argument("Livox fixture point count exceeds uint32");
  }
  livox_ros_driver::CustomMsg::Ptr message(
      new livox_ros_driver::CustomMsg());
  message->header.stamp.fromSec(raw_time_seconds);
  message->points.reserve(points.size());
  for (const LegacyRawMid360Point& input : points) {
    livox_ros_driver::CustomPoint point;
    point.x = input.x;
    point.y = input.y;
    point.z = input.z;
    point.reflectivity = input.reflectivity;
    point.tag = input.tag;
    point.line = input.line;
    point.offset_time = input.offset_time_ns;
    message->points.push_back(point);
  }
  message->point_num = static_cast<std::uint32_t>(points.size());
  livox_pcl_cbk(message);
}

void LegacyFrontendBridge::overrideNewestLidarCloud(
    const LegacyPointCloudOverride& override_values) {
  const auto finiteFloat = [](float value) {
    return std::isfinite(value);
  };
  requireFixture(
      std::all_of(
          override_values.sensor_origin.begin(),
          override_values.sensor_origin.end(),
          finiteFloat) &&
          std::all_of(
              override_values.sensor_orientation_xyzw.begin(),
              override_values.sensor_orientation_xyzw.end(),
              finiteFloat),
      "cloud override metadata must be finite");
  double quaternion_squared_norm = 0.0;
  for (float value : override_values.sensor_orientation_xyzw) {
    quaternion_squared_norm += static_cast<double>(value) * value;
  }
  requireFixture(
      std::abs(quaternion_squared_norm - 1.0) <= 1e-6,
      "cloud override orientation must be unit length");
  for (const std::array<float, 3>& normal :
       override_values.point_normals) {
    requireFixture(
        std::all_of(normal.begin(), normal.end(), finiteFloat),
        "cloud override normals must be finite");
  }

  std::lock_guard<std::mutex> lock(mtx_buffer);
  if (lidar_buffer.empty()) {
    throw std::runtime_error(
        "cannot override a missing preprocessed LiDAR cloud");
  }
  PointCloudXYZI& cloud = *lidar_buffer.back();
  if (override_values.point_normals.size() != cloud.points.size()) {
    throw std::invalid_argument(
        "cloud override normal count differs from preprocessed points");
  }
  const std::uint64_t organized_count =
      static_cast<std::uint64_t>(override_values.width) *
      static_cast<std::uint64_t>(override_values.height);
  if (organized_count != cloud.points.size()) {
    throw std::invalid_argument(
        "cloud override width*height differs from preprocessed points");
  }

  cloud.header.seq = override_values.header_sequence;
  cloud.header.stamp = override_values.header_stamp;
  cloud.header.frame_id = override_values.header_frame_id;
  cloud.width = override_values.width;
  cloud.height = override_values.height;
  cloud.is_dense = override_values.is_dense;
  for (int index = 0; index < 4; ++index) {
    cloud.sensor_origin_[index] =
        override_values.sensor_origin[static_cast<std::size_t>(index)];
  }
  cloud.sensor_orientation_.x() =
      override_values.sensor_orientation_xyzw[0];
  cloud.sensor_orientation_.y() =
      override_values.sensor_orientation_xyzw[1];
  cloud.sensor_orientation_.z() =
      override_values.sensor_orientation_xyzw[2];
  cloud.sensor_orientation_.w() =
      override_values.sensor_orientation_xyzw[3];
  for (std::size_t index = 0; index < cloud.points.size(); ++index) {
    cloud.points[index].normal_x =
        override_values.point_normals[index][0];
    cloud.points[index].normal_y =
        override_values.point_normals[index][1];
    cloud.points[index].normal_z =
        override_values.point_normals[index][2];
  }
}

void LegacyFrontendBridge::queueProcessedLidar(
    double begin_time_seconds,
    const std::vector<float>& offsets_ms) {
  PointCloudXYZI::Ptr cloud(new PointCloudXYZI());
  cloud->points.reserve(offsets_ms.size());
  for (std::size_t index = 0; index < offsets_ms.size(); ++index) {
    PointType point{};
    point.curvature = offsets_ms[index];
    point.intensity = static_cast<float>(index);
    cloud->points.push_back(point);
  }
  cloud->width = static_cast<std::uint32_t>(cloud->points.size());
  cloud->height = 1;
  cloud->is_dense = true;

  std::lock_guard<std::mutex> lock(mtx_buffer);
  lidar_buffer.push_back(cloud);
  time_buffer.push_back(begin_time_seconds);
}

LegacyMeasurementObservation LegacyFrontendBridge::trySync() {
  LegacyMeasurementObservation observation;
  observation.ready = sync_packages(Measures);
  observation.lidar_selected = observation.ready || lidar_pushed;
  if (!observation.lidar_selected) {
    return observation;
  }

  observation.lidar_begin_time = Measures.lidar_beg_time;
  observation.lidar_end_time = Measures.lidar_end_time;
  if (observation.ready) {
    for (const sensor_msgs::Imu::ConstPtr& imu : Measures.imu) {
      observation.imu_times.push_back(imu->header.stamp.toSec());
      observation.imu_samples.push_back(copyImu(imu));
    }
  }
  if (Measures.lidar != nullptr) {
    observation.lidar = copyCloud(*Measures.lidar);
    for (const PointType& point : Measures.lidar->points) {
      observation.point_offsets_ms.push_back(point.curvature);
    }
  }
  return observation;
}

LegacyFrontendState LegacyFrontendBridge::state() const {
  std::lock_guard<std::mutex> lock(mtx_buffer);
  LegacyFrontendState observation;
  observation.lidar_pending = lidar_pushed;
  observation.self_sync_enabled = time_sync_en;
  observation.self_sync_established = timediff_set_flg;
  observation.fixed_lidar_to_imu_offset = time_diff_lidar_to_imu;
  observation.self_sync_offset = timediff_lidar_wrt_imu;
  observation.last_lidar_time = last_timestamp_lidar;
  observation.last_corrected_imu_time = last_timestamp_imu;
  observation.lidar_mean_scan_time = lidar_mean_scantime;
  observation.pending_lidar_end_time = lidar_end_time;
  observation.scan_statistics_count = scan_num;
  observation.lidar_callback_count = scan_count;
  observation.imu_callback_count = publish_count;
  observation.lidar_queue_times.assign(
      time_buffer.begin(), time_buffer.end());
  for (std::size_t index = 0; index < lidar_buffer.size(); ++index) {
    observation.lidar_queue.push_back(
        LegacyQueuedLidarObservation{
            time_buffer[index], copyCloud(*lidar_buffer[index])});
  }
  for (const sensor_msgs::Imu::ConstPtr& imu : imu_buffer) {
    observation.imu_queue_times.push_back(imu->header.stamp.toSec());
    observation.imu_queue.push_back(copyImu(imu));
  }
  if (lidar_pushed && Measures.lidar != nullptr) {
    observation.pending_lidar = copyCloud(*Measures.lidar);
  }
  return observation;
}

LegacySortObservation LegacyFrontendBridge::sortByOffset(
    const std::vector<std::pair<float, int>>& points) const {
  PointType equal_left{};
  PointType equal_right{};
  equal_left.curvature = 1.0f;
  equal_right.curvature = 1.0f;

  LegacySortObservation observation;
  observation.equal_less_forward = time_list(equal_left, equal_right);
  observation.equal_less_reverse = time_list(equal_right, equal_left);

  std::vector<PointType> legacy_points;
  legacy_points.reserve(points.size());
  for (const std::pair<float, int>& input : points) {
    PointType point{};
    point.curvature = input.first;
    point.intensity = static_cast<float>(input.second);
    legacy_points.push_back(point);
  }
  std::sort(legacy_points.begin(), legacy_points.end(), time_list);
  for (const PointType& point : legacy_points) {
    observation.sorted_offsets_ms.push_back(point.curvature);
    if (point.curvature == 1.0f) {
      observation.equal_identity_order.push_back(
          static_cast<int>(point.intensity));
    }
  }
  return observation;
}

struct LegacyRuntimeBridge::Impl {
  // Constructs one completely fresh set of legacy objects for a single case.
  explicit Impl(const LegacyReferenceConfiguration& input)
      : configuration(input),
        output(new PointCloudXYZI()),
        first_scan(input.initial_coordinator.first_scan),
        first_lidar_time_valid(
            input.initial_coordinator.first_lidar_time_valid),
        first_lidar_time_seconds(
            input.initial_coordinator.first_lidar_time_seconds),
        processor_call_count(
            input.initial_coordinator.processor_call_count),
        processor_received_group(
            input.initial_coordinator.processor_received_group),
        fault_latched(input.initial_coordinator.fault_latched),
        epoch_id(input.initial_frontend.epoch) {
    validateConfiguration(configuration);
    frontend.setPreprocessConfiguration(configuration.preprocess);
    frontend.setTimeConfiguration(
        configuration.self_sync_enabled,
        configuration.fixed_lidar_to_imu_offset_seconds);
    frontend.setScanStatistics(
        configuration.initial_frontend.lidar_mean_scan_time_seconds,
        configuration.initial_frontend.scan_statistics_count);

    processor.set_extrinsic(
        makeVector(configuration.extrinsic_translation),
        makeMatrix(configuration.extrinsic_rotation_row_major));
    processor.set_gyr_cov(
        makeVector(configuration.imu_noise.gyroscope));
    processor.set_acc_cov(
        makeVector(configuration.imu_noise.accelerometer));
    processor.set_gyr_bias_cov(
        makeVector(configuration.imu_noise.gyroscope_bias));
    processor.set_acc_bias_cov(
        makeVector(configuration.imu_noise.accelerometer_bias));
    processor.Q.setZero();
    for (int index = 0;
         index < static_cast<int>(kLegacyProcessNoiseDimension);
         ++index) {
      processor.Q(index, index) =
          configuration.process_noise_diagonal[
              static_cast<std::size_t>(index)];
    }

    double limits[kLegacyStateCovarianceDimension];
    std::fill(
        std::begin(limits), std::end(limits), 0.001);
    filter.init_dyn_share(
        get_f,
        df_dx,
        df_dw,
        h_share_model,
        NUM_MAX_ITERATIONS,
        limits);
    state_ikfom initial_state =
        makeInitialState(configuration.initial_state);
    filter.change_x(initial_state);
    LegacyFilter::cov covariance = LegacyFilter::cov::Zero();
    for (int index = 0;
         index < static_cast<int>(kLegacyStateCovarianceDimension);
         ++index) {
      covariance(index, index) =
          configuration.initial_covariance_diagonal[
              static_cast<std::size_t>(index)];
    }
    filter.change_P(covariance);
  }

  LegacyReferenceConfiguration configuration;
  LegacyFrontendBridge frontend;
  ImuProcess processor;
  LegacyFilter filter;
  PointCloudXYZI::Ptr output;
  bool first_scan;
  bool first_lidar_time_valid;
  double first_lidar_time_seconds;
  std::size_t processor_call_count;
  bool processor_received_group;
  bool fault_latched;
  std::uint64_t epoch_id;
};

LegacyRuntimeBridge::LegacyRuntimeBridge(
    const LegacyReferenceConfiguration& configuration)
    : impl_(new Impl(configuration)) {}

LegacyRuntimeBridge::~LegacyRuntimeBridge() = default;

double LegacyRuntimeBridge::pushImu(
    const LegacyRawImuSample& sample) {
  return impl_->frontend.pushImu(sample);
}

void LegacyRuntimeBridge::pushLidar(
    double timestamp_seconds,
    const std::vector<LegacyRawMid360Point>& points) {
  impl_->frontend.pushLidar(timestamp_seconds, points);
}

void LegacyRuntimeBridge::overrideNewestLidarCloud(
    const LegacyPointCloudOverride& override_values) {
  impl_->frontend.overrideNewestLidarCloud(override_values);
}

LegacyReferenceActionObservation LegacyRuntimeBridge::poll(
    LegacyCoordinatorAction expected_action,
    bool expected_output_written) {
  LegacyReferenceActionObservation observation;
  observation.expected_action = expected_action;
  observation.expected_output_written = expected_output_written;
  observation.event_epoch_id = impl_->epoch_id;
  observation.coordinator_before = coordinatorState();
  observation.measurement = impl_->frontend.trySync();
  observation.group_epoch_valid =
      observation.measurement.ready;
  observation.group_epoch_id =
      observation.group_epoch_valid ? impl_->epoch_id : 0;

  if (!observation.measurement.ready) {
    observation.actual_action = LegacyCoordinatorAction::kNotReady;
  } else if (impl_->first_scan) {
    impl_->first_lidar_time_seconds =
        observation.measurement.lidar_begin_time;
    impl_->first_lidar_time_valid = true;
    impl_->processor.first_lidar_time =
        impl_->first_lidar_time_seconds;
    impl_->first_scan = false;
    observation.actual_action =
        LegacyCoordinatorAction::kFirstScanContinue;
  } else {
    impl_->output.reset(new PointCloudXYZI());
    const std::size_t call_index = impl_->processor_call_count;
    impl_->processor.Process(
        Measures, impl_->filter, impl_->output);
    ++impl_->processor_call_count;
    impl_->processor_received_group = true;
    observation.actual_action =
        LegacyCoordinatorAction::kProcessorCalled;
    observation.processor_called = true;
    observation.legacy_output_written = !impl_->output->empty();
    observation.processor_call_index =
        static_cast<std::int64_t>(call_index);
  }

  observation.coordinator_after = coordinatorState();
  observation.frontend_after = frontendState();
  observation.filter_after = filterState();
  observation.processor_output = copyCloud(*impl_->output);

  if (observation.actual_action != expected_action) {
    throw std::runtime_error(
        std::string("legacy action mismatch: expected ") +
        actionName(expected_action) + ", observed " +
        actionName(observation.actual_action));
  }
  if (observation.legacy_output_written != expected_output_written) {
    throw std::runtime_error(
        "legacy output-written expectation mismatch");
  }
  if (expected_action != LegacyCoordinatorAction::kProcessorCalled &&
      expected_output_written) {
    throw std::runtime_error(
        "non-processor action cannot expect output");
  }
  return observation;
}

LegacyFilterObservation LegacyRuntimeBridge::filterState() const {
  return copyFilter(impl_->filter);
}

LegacyFrontendState LegacyRuntimeBridge::frontendState() const {
  LegacyFrontendState observation = impl_->frontend.state();
  observation.epoch_id = impl_->epoch_id;
  return observation;
}

LegacyCoordinatorObservation
LegacyRuntimeBridge::coordinatorState() const {
  LegacyCoordinatorObservation observation;
  observation.first_scan = impl_->first_scan;
  observation.first_lidar_time_valid =
      impl_->first_lidar_time_valid;
  observation.first_lidar_time_seconds =
      impl_->first_lidar_time_seconds;
  observation.processor_call_count =
      impl_->processor_call_count;
  observation.processor_received_group =
      impl_->processor_received_group;
  observation.fault_latched = impl_->fault_latched;
  return observation;
}

}  // namespace internal
}  // namespace test
}  // namespace fast_lio
