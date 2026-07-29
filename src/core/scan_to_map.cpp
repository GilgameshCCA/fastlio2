#include "scan_to_map.hpp"

#include <pcl/filters/voxel_grid.h>
#include <omp.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace fast_lio {
namespace core {
namespace {

// Returns one zeroed output point with only legacy-copied fields populated.
mapping::Point transformedPoint(
    const mapping::Point& source,
    const Eigen::Vector3d& position) {
  mapping::Point result;
  result.x = static_cast<float>(position.x());
  result.y = static_cast<float>(position.y());
  result.z = static_cast<float>(position.z());
  result.intensity = source.intensity;
  return result;
}

// Restores the fresh-cloud metadata used by legacy transformed scratch.
void resetTransformedCloudMetadata(ImuPointCloud& cloud) {
  cloud.header = {};
  cloud.sensor_origin_ = Eigen::Vector4f::Zero();
  cloud.sensor_orientation_ = Eigen::Quaternionf::Identity();
  cloud.is_dense = true;
}

// Builds the exact skew-symmetric cross-product matrix used by legacy code.
Eigen::Matrix3d skewSymmetric(const Eigen::Vector3d& vector) {
  Eigen::Matrix3d result;
  result <<
      0.0, -vector.z(), vector.y(),
      vector.z(), 0.0, -vector.x(),
      -vector.y(), vector.x(), 0.0;
  return result;
}

}  // namespace

// Applies the existing LiDAR-to-IMU-to-world transform.
mapping::Point transformLidarPointToWorld(
    const mapping::Point& point,
    const state_ikfom& state) {
  const Eigen::Vector3d lidar(point.x, point.y, point.z);
  const Eigen::Vector3d world =
      state.rot *
          (state.offset_R_L_I * lidar +
           state.offset_T_L_I) +
      state.pos;
  return transformedPoint(point, world);
}

// Applies only the existing LiDAR-to-IMU extrinsic transform.
mapping::Point transformLidarPointToImu(
    const mapping::Point& point,
    const state_ikfom& state) {
  const Eigen::Vector3d lidar(point.x, point.y, point.z);
  const Eigen::Vector3d imu =
      state.offset_R_L_I * lidar +
      state.offset_T_L_I;
  return transformedPoint(point, imu);
}

// Stores one local-map reference without assuming its internal tree type.
ScanToMap::ScanToMap(
    LocalMap& local_map,
    bool estimate_extrinsics)
    : local_map_(local_map),
      estimate_extrinsics_(estimate_extrinsics) {}

// Prewarms clouds and every point-indexed vector to the fixed source cap.
void ScanToMap::reserve(std::size_t maximum_source_points) {
  downsampled_body_.points.reserve(maximum_source_points);
  downsampled_world_.points.reserve(maximum_source_points);
  normal_by_index_.reserve(maximum_source_points);
  effective_body_.reserve(maximum_source_points);
  effective_normals_.reserve(maximum_source_points);
  neighbors_.reserve(maximum_source_points);
  squared_distances_.reserve(maximum_source_points);
  selected_.reserve(maximum_source_points);
  plane_attempted_.reserve(maximum_source_points);
  plane_accepted_.reserve(maximum_source_points);
  planes_.reserve(maximum_source_points);
  plane_residuals_.reserve(maximum_source_points);
  residual_weights_.reserve(maximum_source_points);
  absolute_residuals_.reserve(maximum_source_points);
}

// Runs the unchanged PCL VoxelGrid filter and prepares indexed scratch.
void ScanToMap::downsample(
    const ImuPointCloud& undistorted,
    double voxel_leaf_size) {
  if (!std::isfinite(voxel_leaf_size) ||
      voxel_leaf_size <= 0.0) {
    throw std::invalid_argument("invalid scan voxel leaf size");
  }
  pcl::VoxelGrid<mapping::Point> filter;
  filter.setLeafSize(
      static_cast<float>(voxel_leaf_size),
      static_cast<float>(voxel_leaf_size),
      static_cast<float>(voxel_leaf_size));
  filter.setInputCloud(undistorted.makeShared());
  filter.filter(downsampled_body_);
  resetFrameStorage(downsampled_body_.size());
}

#ifdef FAST_LIO_MAPPING_ENGINE_TESTING
// Bypasses only the voxel filter for direct frozen measurement cases.
void ScanToMap::setDownsampledPointsForTesting(
    const mapping::PointVector& points) {
  downsampled_body_.clear();
  downsampled_body_.points = points;
  downsampled_body_.width =
      static_cast<std::uint32_t>(points.size());
  downsampled_body_.height = 1;
  downsampled_body_.is_dense = true;
  resetFrameStorage(points.size());
}
#endif

// Restores current-frame logical sizes while preserving prewarmed capacities.
void ScanToMap::resetFrameStorage(std::size_t point_count) {
  downsampled_world_.resize(point_count);
  normal_by_index_.resize(point_count);
  effective_body_.resize(point_count);
  effective_normals_.resize(point_count);
  neighbors_.resize(point_count);
  squared_distances_.resize(point_count);
  selected_.assign(point_count, 0);
  plane_attempted_.assign(point_count, 0);
  plane_accepted_.assign(point_count, 0);
  planes_.assign(point_count, {});
  plane_residuals_.assign(point_count, 0.0F);
  residual_weights_.assign(point_count, 0.0F);
  absolute_residuals_.assign(point_count, 0.0F);
  for (std::size_t index = 0; index < point_count; ++index) {
    neighbors_[index].clear();
    squared_distances_[index].clear();
  }
  effective_point_count_ = 0;
  callback_count_ = 0;
  no_effective_point_diagnostic_count_ = 0;
  neighbor_search_duration_seconds_ = 0.0;
  measurement_model_duration_seconds_ = 0.0;
  resetTransformedCloudMetadata(downsampled_world_);
}

// Replays nearest gating, plane fit, weighting, compression, and Jacobians.
void ScanToMap::evaluate(
    state_ikfom& state,
    esekfom::dyn_share_datastruct<double>& data) {
  const double callback_started = omp_get_wtime();
  ++callback_count_;
  const std::size_t point_count =
      downsampled_body_.size();
  double callback_search_duration_seconds = 0.0;

#ifdef MP_EN
  omp_set_num_threads(MP_PROC_NUM);
#pragma omp parallel for reduction(+:callback_search_duration_seconds)
#endif
  for (int point_index = 0;
       point_index < static_cast<int>(point_count);
       ++point_index) {
    const std::size_t index =
        static_cast<std::size_t>(point_index);
    const mapping::Point& body =
        downsampled_body_.points[index];
    mapping::Point& world =
        downsampled_world_.points[index];
    world = transformLidarPointToWorld(body, state);

    if (data.converge) {
      const double search_started = omp_get_wtime();
      LocalMapNeighbors nearest =
          local_map_.nearest(world);
      callback_search_duration_seconds +=
          omp_get_wtime() - search_started;
      neighbors_[index] = std::move(nearest.points);
      squared_distances_[index] =
          std::move(nearest.squared_distances);
      selected_[index] =
          neighbors_[index].size() >=
              static_cast<std::size_t>(
                  mapping::kNearestNeighborCount) &&
          squared_distances_[index][
              static_cast<std::size_t>(
                  mapping::kNearestNeighborCount - 1)] <=
              mapping::kMaximumNeighborSquaredDistance;
    }
    if (!selected_[index]) {
      continue;
    }

    mapping::Plane<float> plane;
    plane_attempted_[index] = 1;
    const bool plane_accepted = mapping::estimatePlane(
        plane,
        neighbors_[index],
        mapping::kPlaneThreshold);
    plane_accepted_[index] =
        static_cast<std::uint8_t>(plane_accepted);
    for (std::size_t coefficient = 0;
         coefficient < 4;
         ++coefficient) {
      planes_[index][coefficient] =
          plane(static_cast<int>(coefficient));
    }
    const float residual =
        plane(0) * world.x +
        plane(1) * world.y +
        plane(2) * world.z +
        plane(3);
    const Eigen::Vector3d body_vector(
        body.x, body.y, body.z);
    const float weight = static_cast<float>(
        1.0 -
        mapping::kResidualWeightThreshold *
            std::fabs(residual) /
            std::sqrt(body_vector.norm()));
    plane_residuals_[index] = residual;
    residual_weights_[index] = weight;
    selected_[index] = 0;
    if (!plane_accepted ||
        weight <= mapping::kResidualWeightThreshold) {
      continue;
    }

    selected_[index] = 1;
    mapping::Point& normal =
        normal_by_index_[index];
    normal.x = plane(0);
    normal.y = plane(1);
    normal.z = plane(2);
    normal.intensity = residual;
    absolute_residuals_[index] =
        std::fabs(residual);
  }
  neighbor_search_duration_seconds_ +=
      callback_search_duration_seconds;

  effective_point_count_ = 0;
  double total_residual = 0.0;
  for (std::size_t index = 0; index < point_count; ++index) {
    if (!selected_[index]) {
      continue;
    }
    effective_body_[effective_point_count_] =
        downsampled_body_.points[index];
    effective_normals_[effective_point_count_] =
        normal_by_index_[index];
    total_residual += absolute_residuals_[index];
    ++effective_point_count_;
  }
  if (effective_point_count_ == 0) {
    data.valid = false;
    ++no_effective_point_diagnostic_count_;
    measurement_model_duration_seconds_ +=
        omp_get_wtime() - callback_started;
    return;
  }

  data.h_x = Eigen::MatrixXd::Zero(
      static_cast<Eigen::Index>(effective_point_count_),
      12);
  data.h.resize(
      static_cast<Eigen::Index>(effective_point_count_));
  for (std::size_t index = 0;
       index < effective_point_count_;
       ++index) {
    const mapping::Point& laser =
        effective_body_[index];
    const Eigen::Vector3d body(
        laser.x, laser.y, laser.z);
    const Eigen::Matrix3d body_cross =
        skewSymmetric(body);
    const Eigen::Vector3d transformed =
        state.offset_R_L_I * body +
        state.offset_T_L_I;
    const Eigen::Matrix3d transformed_cross =
        skewSymmetric(transformed);

    const mapping::Point& normal_point =
        effective_normals_[index];
    const Eigen::Vector3d normal(
        normal_point.x,
        normal_point.y,
        normal_point.z);
    const Eigen::Vector3d c =
        state.rot.conjugate() * normal;
    const Eigen::Vector3d a =
        transformed_cross * c;
    const Eigen::Index row =
        static_cast<Eigen::Index>(index);
    data.h_x.block<1, 3>(row, 0) =
        normal.transpose();
    data.h_x.block<1, 3>(row, 3) =
        a.transpose();
    if (estimate_extrinsics_) {
      const Eigen::Vector3d b =
          body_cross *
          state.offset_R_L_I.conjugate() * c;
      data.h_x.block<1, 3>(row, 6) =
          b.transpose();
      data.h_x.block<1, 3>(row, 9) =
          c.transpose();
    }
    data.h(row) = -normal_point.intensity;
  }
  (void)total_residual;
  measurement_model_duration_seconds_ +=
      omp_get_wtime() - callback_started;
}

// Updates every world point from the post-IEKF state in legacy index order.
const ImuPointCloud& ScanToMap::transformDownsampledToWorld(
    const state_ikfom& state) {
  downsampled_world_.resize(
      downsampled_body_.size());
  for (std::size_t index = 0;
       index < downsampled_body_.size();
       ++index) {
    downsampled_world_.points[index] =
        transformLidarPointToWorld(
            downsampled_body_.points[index],
            state);
  }
  return downsampled_world_;
}

// Reuses final callback neighbors for the unchanged two-bucket map commit.
LocalMapInsertion ScanToMap::commitToMap(
    const state_ikfom& state,
    bool ekf_initialized) {
  transformDownsampledToWorld(state);
  return local_map_.insert(
      downsampled_world_.points,
      neighbors_,
      ekf_initialized);
}

// Returns current immutable downsampled sensor-frame storage.
const ImuPointCloud& ScanToMap::downsampledBody() const noexcept {
  return downsampled_body_;
}

// Returns current immutable downsampled world-frame storage.
const ImuPointCloud& ScanToMap::downsampledWorld() const noexcept {
  return downsampled_world_;
}

// Copies logical counts without exposing scratch.
ScanToMapStatistics ScanToMap::statistics() const noexcept {
  return {
      effective_point_count_,
      callback_count_,
      no_effective_point_diagnostic_count_,
      neighbor_search_duration_seconds_,
      measurement_model_duration_seconds_};
}

// Copies every relevant vector capacity for long-run assertions.
ScanToMapCapacities ScanToMap::capacities() const noexcept {
  return {
      downsampled_body_.points.capacity(),
      downsampled_world_.points.capacity(),
      neighbors_.capacity(),
      normal_by_index_.capacity(),
      effective_body_.capacity()};
}

// Copies per-index details and never exposes mutable neighbor storage.
std::vector<ScanToMapPointSnapshot>
ScanToMap::pointSnapshots() const {
  std::vector<ScanToMapPointSnapshot> result(
      downsampled_body_.size());
  for (std::size_t index = 0;
       index < result.size();
       ++index) {
    result[index] = {
        downsampled_world_.points[index],
        neighbors_[index],
        squared_distances_[index],
        selected_[index] != 0,
        plane_attempted_[index] != 0,
        plane_accepted_[index] != 0,
        planes_[index],
        plane_residuals_[index],
        residual_weights_[index]};
  }
  return result;
}

// Copies only the logical effective prefix from size-correct scratch.
mapping::PointVector ScanToMap::effectiveBodyPoints() const {
  return {
      effective_body_.begin(),
      effective_body_.begin() +
          static_cast<std::ptrdiff_t>(
              effective_point_count_)};
}

// Copies only the logical normal prefix from size-correct scratch.
mapping::PointVector ScanToMap::effectiveNormals() const {
  return {
      effective_normals_.begin(),
      effective_normals_.begin() +
          static_cast<std::ptrdiff_t>(
              effective_point_count_)};
}

}  // namespace core
}  // namespace fast_lio
