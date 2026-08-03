#include "mapping_engine.hpp"

#include "fast_lio_config_validation.hpp"
#include "imu_processor.hpp"
#include "local_map.hpp"
#include "mapping_math.hpp"
#include "scan_to_map.hpp"

#ifdef FAST_LIO_MAPPING_ENGINE_TESTING
#include "local_map_test_access.hpp"
#include "mapping_engine_test_access.hpp"
#endif

#include <Eigen/Core>
#include <omp.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iterator>
#include <stdexcept>
#include <utility>

namespace fast_lio {
namespace core {
namespace {

// Accepts ordinary decimal calibration rounding without accepting distortion.
constexpr double kRotationValidationTolerance = 1e-5;

// Reports whether one fixed array contains only finite values.
template <std::size_t Size>
bool valuesAreFinite(const std::array<double, Size>& values) {
  return std::all_of(
      values.begin(), values.end(),
      [](double value) { return std::isfinite(value); });
}

// Reports whether the row-major extrinsic is a proper rotation.
bool rotationIsValid(const std::array<double, 9>& values) {
  if (!valuesAreFinite(values)) {
    return false;
  }
  Eigen::Matrix3d rotation;
  rotation <<
      values[0], values[1], values[2],
      values[3], values[4], values[5],
      values[6], values[7], values[8];
  return std::fabs(rotation.determinant() - 1.0) <=
          kRotationValidationTolerance &&
      (rotation.transpose() * rotation)
          .isApprox(
              Eigen::Matrix3d::Identity(),
              kRotationValidationTolerance);
}

}  // namespace

namespace detail {

// Rejects invalid mapping scalars, node limits, or extrinsic rotation.
void validateMappingConfig(const MappingConfig& config) {
  const std::array<double, 9> scalars{
      config.scan_voxel_leaf_size,
      config.map_voxel_leaf_size,
      config.local_map_cube_length,
      config.detection_range,
      config.field_of_view_degrees,
      config.gyroscope_covariance,
      config.accelerometer_covariance,
      config.gyroscope_bias_covariance,
      config.accelerometer_bias_covariance};
  if (!valuesAreFinite(scalars) ||
      !valuesAreFinite(config.lidar_to_imu_translation) ||
      !rotationIsValid(config.lidar_to_imu_rotation) ||
      config.scan_voxel_leaf_size <= 0.0 ||
      config.map_voxel_leaf_size <= 0.0 ||
      config.local_map_cube_length <= 0.0 ||
      config.detection_range <= 0.0 ||
      config.maximum_iterations <= 0 ||
      config.gyroscope_covariance < 0.0 ||
      config.accelerometer_covariance < 0.0 ||
      config.gyroscope_bias_covariance < 0.0 ||
      config.accelerometer_bias_covariance < 0.0 ||
      config.maximum_published_map_nodes <
          kMinimumPublishedMapNodes ||
      config.maximum_published_map_nodes >
          kMaximumPublishedMapNodes) {
    throw std::invalid_argument("invalid mapping configuration");
  }
}

}  // namespace detail

namespace {

// Returns a validated configuration for use before any owner construction.
MappingConfig checkedConfig(MappingConfig config) {
  detail::validateMappingConfig(config);
  return config;
}

// Copies one MTK three-component value into a fixed snapshot array.
template <typename Vector>
std::array<double, 3> vectorSnapshot(const Vector& vector) {
  return {vector[0], vector[1], vector[2]};
}

// Copies one Eigen/MTK rotation into row-major snapshot order.
template <typename Rotation>
std::array<double, 9> rotationSnapshot(const Rotation& rotation) {
  const Eigen::Matrix3d matrix = rotation.toRotationMatrix();
  std::array<double, 9> result{};
  for (int row = 0; row < 3; ++row) {
    for (int column = 0; column < 3; ++column) {
      result[static_cast<std::size_t>(row * 3 + column)] =
          matrix(row, column);
    }
  }
  return result;
}

// Copies the complete current IKFoM x/P without exposing its mutable types.
MappingStateSnapshot stateSnapshot(const ImuFilter& filter) {
  const state_ikfom& state = filter.get_x();
  const ImuFilter::cov& covariance = filter.get_P();
  MappingStateSnapshot result;
  result.position = vectorSnapshot(state.pos);
  result.rotation = rotationSnapshot(state.rot);
  const auto orientation_coefficients = state.rot.coeffs();
  result.orientation_quaternion = {
      orientation_coefficients[0],
      orientation_coefficients[1],
      orientation_coefficients[2],
      orientation_coefficients[3]};
  result.extrinsic_rotation =
      rotationSnapshot(state.offset_R_L_I);
  const auto extrinsic_orientation_coefficients =
      state.offset_R_L_I.coeffs();
  result.extrinsic_orientation_quaternion = {
      extrinsic_orientation_coefficients[0],
      extrinsic_orientation_coefficients[1],
      extrinsic_orientation_coefficients[2],
      extrinsic_orientation_coefficients[3]};
  result.extrinsic_translation =
      vectorSnapshot(state.offset_T_L_I);
  result.velocity = vectorSnapshot(state.vel);
  result.gyroscope_bias = vectorSnapshot(state.bg);
  result.accelerometer_bias = vectorSnapshot(state.ba);
  result.gravity = vectorSnapshot(state.grav);
  for (int row = 0; row < covariance.rows(); ++row) {
    for (int column = 0; column < covariance.cols(); ++column) {
      result.covariance[
          static_cast<std::size_t>(row * covariance.cols() + column)] =
          covariance(row, column);
    }
  }
  return result;
}

// Copies one PCL cloud's small metadata into the result value boundary.
MappingCloudMetadata cloudMetadata(const ImuPointCloud& cloud) {
  MappingCloudMetadata result;
  result.sequence = cloud.header.seq;
  result.stamp = cloud.header.stamp;
  result.frame_id = cloud.header.frame_id;
  result.width = cloud.width;
  result.height = cloud.height;
  result.is_dense = cloud.is_dense;
  for (std::size_t index = 0; index < 4; ++index) {
    result.sensor_origin[index] =
        cloud.sensor_origin_[static_cast<Eigen::Index>(index)];
  }
  result.sensor_orientation = {
      cloud.sensor_orientation_.x(),
      cloud.sensor_orientation_.y(),
      cloud.sensor_orientation_.z(),
      cloud.sensor_orientation_.w()};
  return result;
}

// Forms one immutable contiguous view over engine-owned PCL storage.
MappingPointCloudView cloudView(const ImuPointCloud& cloud) {
  MappingPointCloudView result;
  result.cloud = &cloud;
  result.data = cloud.empty() ? nullptr : cloud.points.data();
  result.size = cloud.size();
  result.metadata = cloudMetadata(cloud);
  return result;
}

// Returns fresh transformed-cloud metadata without constructing a PCL cloud.
MappingCloudMetadata transformedCloudMetadata(
    std::size_t point_count) {
  MappingCloudMetadata result;
  result.width = static_cast<std::uint32_t>(point_count);
  result.height = 1;
  result.is_dense = true;
  result.sensor_orientation[3] = 1.0F;
  return result;
}

// Recreates the fresh transformed-cloud metadata used by legacy publishers.
void resetTransformedCloud(
    std::size_t point_count,
    ImuPointCloud& cloud) {
  cloud.header = {};
  cloud.sensor_origin_ = Eigen::Vector4f::Zero();
  cloud.sensor_orientation_ = Eigen::Quaternionf::Identity();
  cloud.is_dense = true;
  cloud.resize(point_count);
}

// Transforms one cloud into caller storage or the synchronous PCL scratch.
template <typename Transform>
MappingPointCloudView transformCloud(
    const ImuPointCloud& source,
    const state_ikfom& state,
    Transform transform,
    MappingPointCloudBuffer destination,
    ImuPointCloud& fallback) {
  if (destination.data != nullptr) {
    for (std::size_t index = 0; index < source.size(); ++index) {
      destination.data[index] =
          transform(source.points[index], state);
    }
    MappingPointCloudView result;
    result.data = source.empty() ? nullptr : destination.data;
    result.size = source.size();
    result.metadata = transformedCloudMetadata(source.size());
    return result;
  }

  ImuPointCloud& target = fallback;
  resetTransformedCloud(source.size(), target);
  for (std::size_t index = 0; index < source.size(); ++index) {
    target.points[index] = transform(source.points[index], state);
  }
  return cloudView(target);
}

// Maps current IKFoM P into ROS pose covariance order without frame lag.
std::array<double, 36> odometryCovariance(const ImuFilter& filter) {
  const ImuFilter::cov& covariance = filter.get_P();
  std::array<double, 36> result{};
  for (int output_row = 0; output_row < 6; ++output_row) {
    const int state_row =
        output_row < 3 ? output_row + 3 : output_row - 3;
    for (int output_column = 0;
         output_column < 6;
         ++output_column) {
      const int state_column =
          output_column < 3
              ? output_column + 3
              : output_column - 3;
      result[static_cast<std::size_t>(
          output_row * 6 + output_column)] =
          covariance(state_row, state_column);
    }
  }
  return result;
}

// Constructs one closed nonfault result without exposing stale point views.
MappingResult nonfaultResult(MappingProcessStatus status) {
  MappingResult result;
  result.status = status;
  result.fault = MappingFaultReason::kNone;
  return result;
}

// Constructs one closed fault result without exposing normal output.
MappingResult faultResult(MappingFaultReason reason) {
  MappingResult result;
  result.status = MappingProcessStatus::kFault;
  result.fault = reason;
  return result;
}

// Checks values that must fail before owned processor/filter/map mutation.
MappingFaultReason preflightFault(
    const MeasurementGroup& measurement,
    double first_lidar_time_seconds,
    const MappingOutputRequest& output_request) {
  if (measurement.lidar == nullptr ||
      !std::isfinite(first_lidar_time_seconds) ||
      !std::isfinite(measurement.lidar_begin_time_seconds) ||
      !std::isfinite(measurement.lidar_end_time_seconds) ||
      measurement.lidar_begin_time_seconds >
          measurement.lidar_end_time_seconds ||
      first_lidar_time_seconds >
          measurement.lidar_begin_time_seconds) {
    return MappingFaultReason::kInvalidInput;
  }
  if (measurement.lidar->size() >
      kMaximumMappingSourcePoints) {
    return MappingFaultReason::kSourcePointCapacity;
  }
  const auto destination_is_invalid =
      [&measurement](const MappingPointCloudBuffer& destination) {
        return (destination.data == nullptr) !=
                (destination.capacity == 0) ||
            (destination.data != nullptr &&
             destination.capacity < measurement.lidar->size());
      };
  if ((output_request.undistorted_world &&
       destination_is_invalid(
           output_request.undistorted_world_destination)) ||
      (output_request.undistorted_imu_body &&
       destination_is_invalid(
           output_request.undistorted_imu_body_destination))) {
    return MappingFaultReason::kInvalidInput;
  }
  return MappingFaultReason::kNone;
}

// Converts one internal map snapshot into its source-only memory value.
MappingMemoryStatistics mapMemoryStatistics(
    const LocalMapStatistics& map) {
  MappingMemoryStatistics statistics;
  statistics.published_nodes = map.published_nodes;
  statistics.rebuild_candidate_nodes = map.rebuild_candidate_nodes;
  statistics.detached_old_pending_delete_nodes =
      map.detached_old_pending_delete_nodes;
  statistics.live_nodes = map.live_nodes;
  statistics.live_nodes_high_water = map.live_nodes_high_water;
  statistics.live_nodes_limit = map.live_nodes_limit;
  statistics.rebuild_log_operations = map.rebuild_log_operations;
  statistics.rebuild_log_operations_high_water =
      map.rebuild_log_operations_high_water;
  statistics.rebuild_log_operations_limit =
      map.rebuild_log_operations_limit;
  return statistics;
}

// Copies bounded physical map and rebuild-log ownership into a value snapshot.
MappingMemoryStatistics captureMapMemoryStatistics(
    LocalMap& local_map) {
  return mapMemoryStatistics(local_map.statistics());
}

// Copies one coherent local-map sample into per-group public statistics.
void captureMapStatistics(
    const LocalMapStatistics& map,
    MappingStatistics& statistics) {
  statistics.map_total_point_count = map.total_point_count;
  statistics.map_valid_point_count = map.valid_point_count;
  statistics.map_memory = mapMemoryStatistics(map);
}

// Finalizes one result and converts any observed map fail-stop before output.
MappingResult withMapStatistics(
    LocalMap& local_map,
    MappingResult result) {
  const LocalMapStatistics map = local_map.statistics();
  if (!map.usable && result.fault != MappingFaultReason::kMapCapacity) {
    const std::optional<MappingPropagationProof> propagation =
        result.propagation;
    const std::size_t callback_count =
        result.statistics.measurement_callback_count;
    const std::size_t no_effective_count =
        result.statistics.no_effective_point_diagnostic_count;
    result = faultResult(MappingFaultReason::kMapCapacity);
    result.propagation = propagation;
    result.statistics.measurement_callback_count = callback_count;
    result.statistics.no_effective_point_diagnostic_count =
        no_effective_count;
  }
  captureMapStatistics(map, result.statistics);
  return result;
}

// Returns the current LiDAR origin in world coordinates.
std::array<double, 3> lidarWorldPosition(
    const state_ikfom& state) {
  const Eigen::Vector3d position =
      state.pos +
      state.rot * state.offset_T_L_I;
  return {position.x(), position.y(), position.z()};
}

}  // namespace

/**
 * Complete hidden owner set behind the synchronous mapping API.
 *
 * Declaration order keeps the borrowed ScanToMap map reference valid until
 * the matcher is destroyed. No owned algorithm object crosses the API.
 */
class MappingEngine::Impl {
 public:
  // Validates config and initializes the owned filter/processor boundary.
  explicit Impl(MappingConfig input_config)
      : config(checkedConfig(std::move(input_config))),
        local_map(
            config.map_voxel_leaf_size,
            config.local_map_cube_length,
            config.detection_range,
            config.maximum_published_map_nodes),
        scan_to_map(
            local_map,
            config.estimate_extrinsics) {
    double limits[23];
    std::fill(std::begin(limits), std::end(limits), 0.001);
    filter.init_dyn_share(
        get_f,
        df_dx,
        df_dw,
        [this](
            state_ikfom& state,
            esekfom::dyn_share_datastruct<double>& data) {
          scan_to_map.evaluate(state, data);
        },
        config.maximum_iterations,
        limits);

    Eigen::Matrix3d rotation;
    rotation <<
        config.lidar_to_imu_rotation[0],
        config.lidar_to_imu_rotation[1],
        config.lidar_to_imu_rotation[2],
        config.lidar_to_imu_rotation[3],
        config.lidar_to_imu_rotation[4],
        config.lidar_to_imu_rotation[5],
        config.lidar_to_imu_rotation[6],
        config.lidar_to_imu_rotation[7],
        config.lidar_to_imu_rotation[8];
    const Eigen::Vector3d translation(
        config.lidar_to_imu_translation[0],
        config.lidar_to_imu_translation[1],
        config.lidar_to_imu_translation[2]);
    imu_processor.setExtrinsic(translation, rotation);
    imu_processor.setGyroscopeCovariance(
        Eigen::Vector3d::Constant(config.gyroscope_covariance));
    imu_processor.setAccelerometerCovariance(
        Eigen::Vector3d::Constant(config.accelerometer_covariance));
    imu_processor.setGyroscopeBiasCovariance(
        Eigen::Vector3d::Constant(
            config.gyroscope_bias_covariance));
    imu_processor.setAccelerometerBiasCovariance(
        Eigen::Vector3d::Constant(
            config.accelerometer_bias_covariance));
    scan_to_map.reserve(kMaximumMappingSourcePoints);
    undistorted.points.reserve(kMaximumMappingSourcePoints);
    undistorted_world.points.reserve(
        kMaximumMappingSourcePoints);
    undistorted_imu_body.points.reserve(
        kMaximumMappingSourcePoints);
  }

  MappingConfig config;
  ImuFilter filter;
  ImuProcessor imu_processor;
  LocalMap local_map;
  ScanToMap scan_to_map;
  ImuPointCloud undistorted;
  ImuPointCloud undistorted_world;
  ImuPointCloud undistorted_imu_body;
#ifdef FAST_LIO_MAPPING_ENGINE_TESTING
  std::size_t undistorted_world_transform_count = 0;
  std::size_t undistorted_imu_body_transform_count = 0;
#endif
};

// Constructs the hidden downstream owner set after validating configuration.
MappingEngine::MappingEngine(MappingConfig config)
    : impl_(std::make_unique<Impl>(std::move(config))) {}

// Destroys hidden owners in their declared dependency order.
MappingEngine::~MappingEngine() = default;

// Copies the current bounded map and rebuild-log ownership counters.
MappingMemoryStatistics MappingEngine::memoryStatistics() const {
  return captureMapMemoryStatistics(impl_->local_map);
}

// Processes exactly one group through the owned initialization/mapping state.
MappingResult MappingEngine::process(
    const MeasurementGroup& measurement,
    double first_lidar_time_seconds,
    MappingOutputRequest output_request) {
  const double processing_started = omp_get_wtime();
  const MappingFaultReason preflight =
      preflightFault(
          measurement,
          first_lidar_time_seconds,
          output_request);
  if (preflight != MappingFaultReason::kNone) {
    return withMapStatistics(
        impl_->local_map, faultResult(preflight));
  }

  const ImuProcessResult imu_result =
      impl_->imu_processor.process(
          measurement,
          impl_->filter,
          impl_->undistorted);
  if (imu_result.status == ImuProcessStatus::kFault) {
    return withMapStatistics(
        impl_->local_map,
        faultResult(MappingFaultReason::kImuProcessing));
  }
  if (imu_result.status == ImuProcessStatus::kInitializing) {
    MappingResult result =
        nonfaultResult(MappingProcessStatus::kInitializing);
    result.initialization_completed =
        imu_result.initialization_completed;
    return withMapStatistics(
        impl_->local_map, std::move(result));
  }
  if (!imu_result.processed_end_time_seconds.has_value() ||
      *imu_result.processed_end_time_seconds !=
          measurement.lidar_end_time_seconds) {
    return withMapStatistics(
        impl_->local_map,
        faultResult(MappingFaultReason::kPropagationProof));
  }

  const MappingPropagationProof proof{
      measurement.epoch_id,
      measurement.lidar_begin_time_seconds,
      measurement.lidar_end_time_seconds,
      *imu_result.processed_end_time_seconds};
  if (impl_->undistorted.empty()) {
    MappingResult result =
        nonfaultResult(MappingProcessStatus::kEmptyScan);
    result.propagation = proof;
    return withMapStatistics(
        impl_->local_map, std::move(result));
  }

  const state_ikfom propagated_state = impl_->filter.get_x();
  LocalMapUpdate map_update;
  try {
    map_update = impl_->local_map.updateFieldOfView(
        lidarWorldPosition(propagated_state));
  } catch (const LocalMapCapacityError&) {
    MappingResult fault =
        faultResult(MappingFaultReason::kMapCapacity);
    fault.propagation = proof;
    return withMapStatistics(
        impl_->local_map, std::move(fault));
  }
  impl_->scan_to_map.downsample(
      impl_->undistorted,
      impl_->config.scan_voxel_leaf_size);
  const double downsample_finished = omp_get_wtime();

  MappingStatistics statistics;
  statistics.undistorted_point_count =
      impl_->undistorted.size();
  statistics.downsampled_point_count =
      impl_->scan_to_map.downsampledBody().size();
  statistics.deleted_point_count =
      map_update.deleted_point_count;

  const LocalMapStatistics before_map =
      impl_->local_map.statistics();
  statistics.map_total_point_count_before_update =
      before_map.total_point_count;
  statistics.map_valid_point_count_before_update =
      before_map.valid_point_count;
  if (!before_map.tree_initialized) {
    const ImuPointCloud& world =
        impl_->scan_to_map.transformDownsampledToWorld(
            propagated_state);
    LocalMapInitializationStatus initialized;
    try {
      initialized = impl_->local_map.initialize(world.points);
    } catch (const LocalMapCapacityError&) {
      MappingResult fault =
          faultResult(MappingFaultReason::kMapCapacity);
      fault.propagation = proof;
      return withMapStatistics(
          impl_->local_map, std::move(fault));
    }
    const MappingProcessStatus status =
        initialized == LocalMapInitializationStatus::kInitialized
            ? MappingProcessStatus::kMapInitialized
            : MappingProcessStatus::kMapInitializationDeferred;
    MappingResult result = nonfaultResult(status);
    result.propagation = proof;
    result.statistics = statistics;
    return withMapStatistics(
        impl_->local_map, std::move(result));
  }

  if (impl_->scan_to_map.downsampledBody().size() <
      static_cast<std::size_t>(
          mapping::kNearestNeighborCount)) {
    MappingResult result =
        nonfaultResult(MappingProcessStatus::kTooFewPoints);
    result.propagation = proof;
    result.statistics = statistics;
    return withMapStatistics(
        impl_->local_map, std::move(result));
  }

  MappingResult result =
      nonfaultResult(MappingProcessStatus::kUpdated);
  result.propagation = proof;
  result.pre_update_state = stateSnapshot(impl_->filter);

  double solve_time_seconds = 0.0;
  const double update_started = omp_get_wtime();
  try {
    impl_->filter.update_iterated_dyn_share_modified(
        mapping::kLaserPointCovariance,
        solve_time_seconds);
  } catch (const LocalMapCapacityError&) {
    MappingResult fault =
        faultResult(MappingFaultReason::kMapCapacity);
    fault.propagation = proof;
    return withMapStatistics(
        impl_->local_map, std::move(fault));
  }
  const double update_finished = omp_get_wtime();
  result.post_update_state = stateSnapshot(impl_->filter);
  result.current_odometry_covariance =
      odometryCovariance(impl_->filter);

  const state_ikfom updated_state = impl_->filter.get_x();
  const bool ekf_initialized =
      measurement.lidar_begin_time_seconds -
          first_lidar_time_seconds >=
      mapping::kInitializationDurationSeconds;
  const double map_commit_started = omp_get_wtime();
  try {
    const LocalMapInsertion inserted =
        impl_->scan_to_map.commitToMap(
            updated_state,
            ekf_initialized);
    statistics.inserted_point_count =
        inserted.insertedPointCount();
    result.timings.map_incremental_seconds =
        inserted.insertion_duration_seconds;
  } catch (const LocalMapCapacityError&) {
    MappingResult fault =
        faultResult(MappingFaultReason::kMapCapacity);
    fault.propagation = proof;
    const ScanToMapStatistics matcher =
        impl_->scan_to_map.statistics();
    fault.statistics.measurement_callback_count =
        matcher.callback_count;
    fault.statistics.no_effective_point_diagnostic_count =
        matcher.no_effective_point_diagnostic_count;
    return withMapStatistics(
        impl_->local_map, std::move(fault));
  } catch (const std::exception&) {
    MappingResult fault =
        faultResult(MappingFaultReason::kMapCommit);
    fault.propagation = proof;
    const ScanToMapStatistics matcher =
        impl_->scan_to_map.statistics();
    fault.statistics.measurement_callback_count =
        matcher.callback_count;
    fault.statistics.no_effective_point_diagnostic_count =
        matcher.no_effective_point_diagnostic_count;
    return withMapStatistics(
        impl_->local_map, std::move(fault));
  }
  const double map_commit_finished = omp_get_wtime();

  if (output_request.undistorted_world) {
    result.undistorted_world = transformCloud(
        impl_->undistorted,
        updated_state,
        transformLidarPointToWorld,
        output_request.undistorted_world_destination,
        impl_->undistorted_world);
#ifdef FAST_LIO_MAPPING_ENGINE_TESTING
    ++impl_->undistorted_world_transform_count;
#endif
  }
  if (output_request.undistorted_imu_body) {
    result.undistorted_imu_body = transformCloud(
        impl_->undistorted,
        updated_state,
        transformLidarPointToImu,
        output_request.undistorted_imu_body_destination,
        impl_->undistorted_imu_body);
#ifdef FAST_LIO_MAPPING_ENGINE_TESTING
    ++impl_->undistorted_imu_body_transform_count;
#endif
  }

  const ScanToMapStatistics matcher =
      impl_->scan_to_map.statistics();
  statistics.effective_point_count =
      matcher.effective_point_count;
  statistics.measurement_callback_count =
      matcher.callback_count;
  statistics.no_effective_point_diagnostic_count =
      matcher.no_effective_point_diagnostic_count;
  result.undistorted_lidar = cloudView(impl_->undistorted);
  result.downsampled_lidar =
      cloudView(impl_->scan_to_map.downsampledBody());
  result.downsampled_world =
      cloudView(impl_->scan_to_map.downsampledWorld());
  result.logical_stages = {
      MappingLogicalStage::kPreUpdateLog,
      MappingLogicalStage::kMeasurementDiagnostics,
      MappingLogicalStage::kCurrentOdometry,
      MappingLogicalStage::kMapCommit,
      MappingLogicalStage::kPathCloudPcdStatistics};
  result.logical_stage_count = result.logical_stages.size();
  result.output_eligible = true;
  result.session_relative_lidar_begin_time_seconds =
      measurement.lidar_begin_time_seconds -
      first_lidar_time_seconds;
  result.statistics = statistics;
  result.timings.imu_and_downsample_seconds =
      downsample_finished - processing_started;
  result.timings.matching_seconds =
      matcher.matching_duration_seconds;
  result.timings.jacobian_construction_seconds =
      matcher.jacobian_construction_duration_seconds;
  result.timings.filter_solve_seconds =
      solve_time_seconds;
  result.timings.measurement_update_seconds =
      update_finished - update_started;
  result.timings.pre_map_commit_seconds =
      map_commit_started - downsample_finished;
  result.timings.map_delete_seconds =
      map_update.deletion_duration_seconds;
  result.timings.total_seconds =
      map_commit_finished - processing_started;
  return withMapStatistics(
      impl_->local_map, std::move(result));
}

#ifdef FAST_LIO_MAPPING_ENGINE_TESTING
// Arms one exception after the downsampled map bucket has been submitted.
void MappingEngineTestAccess::failNextMapCommitAfterDownsampledAdd(
    MappingEngine& engine) {
  LocalMapTestAccess::failNextInsertAfterDownsampledAdd(
      engine.impl_->local_map);
}

// Arms one exception after the direct map bucket has been submitted.
void MappingEngineTestAccess::failNextMapCommitAfterDirectAdd(
    MappingEngine& engine) {
  LocalMapTestAccess::failNextInsertAfterDirectAdd(
      engine.impl_->local_map);
}

// Arms one capacity fail-stop after the downsampled map bucket mutates.
void MappingEngineTestAccess::failNextMapCapacityAfterDownsampledAdd(
    MappingEngine& engine) {
  LocalMapTestAccess::failNextInsertCapacityAfterDownsampledAdd(
      engine.impl_->local_map);
}

// Latches a real asynchronous-style map fault before result finalization.
void MappingEngineTestAccess::faultMapCapacity(
    MappingEngine& engine) {
  LocalMapTestAccess::faultRebuildLog(engine.impl_->local_map);
}

// Builds a physical-node fixture without exposing LocalMap or point storage.
void MappingEngineTestAccess::rebuildMapWithDistinctPoints(
    MappingEngine& engine,
    const std::size_t point_count) {
  mapping::PointVector points;
  points.reserve(point_count);
  for (std::size_t index = 0; index < point_count; ++index) {
    mapping::Point point;
    point.x = static_cast<float>(index);
    point.y = static_cast<float>(index % 17U) * 0.01F;
    point.z = static_cast<float>(index % 29U) * 0.01F;
    points.push_back(point);
  }
  LocalMapTestAccess::rebuildUnchecked(
      engine.impl_->local_map,
      points);
}

// Reuses the production state copier for exact output-field fixtures.
MappingStateSnapshot MappingEngineTestAccess::snapshotState(
    const state_ikfom& state) {
  ImuFilter filter;
  state_ikfom copied_state = state;
  filter.change_x(copied_state);
  return stateSnapshot(filter);
}

// Reuses the production current-covariance mapper for frozen D3 fixtures.
std::array<double, 36>
MappingEngineTestAccess::snapshotOdometryCovariance(
    const ImuFilter& filter) {
  return odometryCovariance(filter);
}

// Copies current state, local-map counts, and prewarmed matcher capacities.
MappingEngineSnapshot MappingEngine::snapshot() const {
  MappingEngineSnapshot result;
  result.state = stateSnapshot(impl_->filter);
  const LocalMapStatistics map = impl_->local_map.statistics();
  result.map_initialized = map.tree_initialized;
  result.map_total_point_count = map.total_point_count;
  result.map_valid_point_count = map.valid_point_count;
  const ScanToMapCapacities capacities =
      impl_->scan_to_map.capacities();
  result.world_point_capacity =
      capacities.world_point_capacity;
  result.neighbor_capacity =
      capacities.neighbor_capacity;
  result.normal_capacity =
      capacities.normal_capacity;
  result.effective_point_capacity =
      capacities.effective_point_capacity;
  result.undistorted_world_transform_count =
      impl_->undistorted_world_transform_count;
  result.undistorted_imu_body_transform_count =
      impl_->undistorted_imu_body_transform_count;
  return result;
}
#endif

}  // namespace core
}  // namespace fast_lio
