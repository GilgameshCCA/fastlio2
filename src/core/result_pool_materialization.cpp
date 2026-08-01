#include "result_pool_control_block.hpp"

#include <array>
#include <cstdlib>
#include <stdexcept>

namespace fast_lio {
namespace core {
namespace detail {
namespace {

// Copies one mapping state value without exposing its internal type.
StateSnapshot copyState(const MappingStateSnapshot& source) {
  StateSnapshot result;
  result.position = source.position;
  result.rotation = source.rotation;
  result.orientation_quaternion =
      source.orientation_quaternion;
  result.extrinsic_rotation = source.extrinsic_rotation;
  result.extrinsic_orientation_quaternion =
      source.extrinsic_orientation_quaternion;
  result.extrinsic_translation =
      source.extrinsic_translation;
  result.velocity = source.velocity;
  result.gyroscope_bias = source.gyroscope_bias;
  result.accelerometer_bias = source.accelerometer_bias;
  result.gravity = source.gravity;
  result.covariance = source.covariance;
  return result;
}

// Copies one mapping cloud's small PCL-compatible metadata value.
PointCloudMetadata copyMetadata(
    const MappingCloudMetadata& source) {
  PointCloudMetadata result;
  result.sequence = source.sequence;
  result.stamp = source.stamp;
  result.frame_id = source.frame_id;
  result.width = source.width;
  result.height = source.height;
  result.is_dense = source.is_dense;
  result.sensor_origin = source.sensor_origin;
  result.sensor_orientation = source.sensor_orientation;
  return result;
}

// Returns one mutable public point view field by fixed product index.
PointCloudView& resultView(
    FrameResult& result,
    std::size_t product) {
  switch (product) {
    case 0:
      return result.undistorted_lidar;
    case 1:
      return result.downsampled_lidar;
    case 2:
      return result.undistorted_world;
    case 3:
      return result.downsampled_world;
    case 4:
      return result.undistorted_imu_body;
  }
  std::abort();
}

// Returns one immutable mapping point view by fixed product index.
const MappingPointCloudView& mappingView(
    const MappingResult& result,
    std::size_t product) {
  switch (product) {
    case 0:
      return result.undistorted_lidar;
    case 1:
      return result.downsampled_lidar;
    case 2:
      return result.undistorted_world;
    case 3:
      return result.downsampled_world;
    case 4:
      return result.undistorted_imu_body;
  }
  std::abort();
}

// Returns whether mapping writes this product directly into its result slot.
bool isDirectProduct(std::size_t product) noexcept {
  return product == 2 || product == 4;
}

}  // namespace

// Resizes direct full-cloud buffers within their preallocated capacities.
MappingOutputRequest
ResultPoolControlBlock::prepareMappingOutput(
    std::size_t slot) {
  std::lock_guard<std::mutex> lock(mutex_);
  MappingOutputRequest request;
  request.undistorted_world = selected_[2];
  request.undistorted_imu_body = selected_[4];
  if (selected_[2]) {
    auto& points = slots_[slot].points[2];
    points.resize(kMaximumMappingSourcePoints);
    request.undistorted_world_destination = {
        points.data(), points.size()};
  }
  if (selected_[4]) {
    auto& points = slots_[slot].points[4];
    points.resize(kMaximumMappingSourcePoints);
    request.undistorted_imu_body_destination = {
        points.data(), points.size()};
  }
  return request;
}

// Materializes one eligible mapping value into its exclusively held slot.
void ResultPoolControlBlock::materialize(
    std::size_t slot,
    std::uint64_t session_id,
    double preprocessing_seconds,
    const MappingResult& mapping_result) {
  if (!mapping_result.output_eligible ||
      mapping_result.status != MappingProcessStatus::kUpdated ||
      !mapping_result.propagation.has_value() ||
      !mapping_result.pre_update_state.has_value() ||
      !mapping_result.post_update_state.has_value()) {
    throw std::logic_error(
        "only complete eligible mapping results can be materialized");
  }

  std::lock_guard<std::mutex> lock(mutex_);
  ResultSlot& target = slots_[slot];
  target.result = {};
  target.result.session_id = session_id;
  target.result.epoch_id =
      mapping_result.propagation->epoch_id;
  target.result.lidar_begin_time_seconds =
      mapping_result.propagation->lidar_begin_time_seconds;
  target.result.lidar_end_time_seconds =
      mapping_result.propagation->lidar_end_time_seconds;
  target.result.session_relative_lidar_begin_time_seconds =
      mapping_result.session_relative_lidar_begin_time_seconds;
  target.result.pre_update_state =
      copyState(*mapping_result.pre_update_state);
  target.result.post_update_state =
      copyState(*mapping_result.post_update_state);
  target.result.current_odometry_covariance =
      mapping_result.current_odometry_covariance;
  target.result.statistics = {
      mapping_result.statistics.undistorted_point_count,
      mapping_result.statistics.downsampled_point_count,
      mapping_result.statistics.effective_point_count,
      mapping_result.statistics.measurement_callback_count,
      mapping_result.statistics
          .no_effective_point_diagnostic_count,
      mapping_result.statistics.map_total_point_count,
      mapping_result.statistics.map_valid_point_count,
      mapping_result.statistics
          .map_total_point_count_before_update,
      mapping_result.statistics
          .map_valid_point_count_before_update,
      mapping_result.statistics.inserted_point_count,
      mapping_result.statistics.deleted_point_count};
  target.result.timings = {
      preprocessing_seconds,
      mapping_result.timings.imu_and_downsample_seconds,
      mapping_result.timings.matching_seconds,
      mapping_result.timings.jacobian_construction_seconds,
      mapping_result.timings.filter_solve_seconds,
      mapping_result.timings.measurement_update_seconds,
      mapping_result.timings.pre_map_commit_seconds,
      mapping_result.timings.map_incremental_seconds,
      mapping_result.timings.map_delete_seconds,
      mapping_result.timings.total_seconds};

#ifdef FAST_LIO_CORE_TESTING
  std::array<bool, 5> direct{};
  std::array<bool, 5> copied{};
#endif
  for (std::size_t product = 0;
       product < selected_.size();
       ++product) {
    auto& points = target.points[product];
    PointCloudView& view =
        resultView(target.result, product);
    if (!selected_[product]) {
      points.clear();
      view = {};
      continue;
    }

    const MappingPointCloudView& source =
        mappingView(mapping_result, product);
    if (source.size > points.capacity() ||
        (source.size != 0 && source.data == nullptr)) {
      throw std::logic_error(
          "mapping product exceeds fixed result storage");
    }
    if (source.data == points.data()) {
      if (source.size > points.size()) {
        throw std::logic_error(
            "mapping product exceeds constructed result storage");
      }
#ifdef FAST_LIO_CORE_TESTING
      direct[product] = true;
#endif
    } else if (source.size == 0) {
      if (!isDirectProduct(product)) {
        points.clear();
      }
#ifdef FAST_LIO_CORE_TESTING
      copied[product] = true;
#endif
    } else {
      points.assign(
          source.data, source.data + source.size);
#ifdef FAST_LIO_CORE_TESTING
      copied[product] = true;
#endif
    }
    view.data = source.size == 0 ? nullptr : points.data();
    view.size = source.size;
    view.metadata = copyMetadata(source.metadata);
  }

#ifdef FAST_LIO_CORE_TESTING
  ++materialized_result_count_;
  for (std::size_t product = 0;
       product < selected_.size();
       ++product) {
    if (selected_[product]) {
      ++materialized_product_count_[product];
    }
    if (direct[product]) {
      ++direct_product_count_[product];
    }
    if (copied[product]) {
      ++copied_product_count_[product];
    }
  }
#endif
}

}  // namespace detail
}  // namespace core
}  // namespace fast_lio
