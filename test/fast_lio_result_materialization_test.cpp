#include "fast_lio_core_lifecycle_test_support.hpp"
#include "result_pool.hpp"
#include "result_pool_test_access.hpp"

#include <array>
#include <cstdint>
#include <vector>

namespace {

using namespace fast_lio::core;
using namespace fast_lio::core::detail;
using namespace fast_lio::core::test;
using namespace fast_lio::core::testing;

// Returns one point with every preserved field distinguishable.
PointCloudView::Point makeProductPoint(float seed) {
  PointCloudView::Point point;
  point.x = seed + 1.0F;
  point.y = seed + 2.0F;
  point.z = seed + 3.0F;
  point.intensity = seed + 4.0F;
  point.normal_x = seed + 5.0F;
  point.normal_y = seed + 6.0F;
  point.normal_z = seed + 7.0F;
  point.curvature = seed + 8.0F;
  return point;
}

// Returns metadata with every copied field distinguishable.
MappingCloudMetadata makeMappingMetadata(std::uint32_t seed) {
  MappingCloudMetadata metadata;
  metadata.sequence = seed;
  metadata.stamp = seed + 100;
  metadata.frame_id = "materialized_" + std::to_string(seed);
  metadata.width = 1;
  metadata.height = 1;
  metadata.is_dense = true;
  metadata.sensor_origin = {
      static_cast<float>(seed), 2.0F, 3.0F, 4.0F};
  metadata.sensor_orientation = {
      0.1F, 0.2F, 0.3F, 0.4F};
  return metadata;
}

// Returns one immediate mapping view over caller-owned test points.
MappingPointCloudView makeMappingView(
    const std::vector<PointCloudView::Point>& points,
    std::uint32_t seed) {
  MappingPointCloudView view;
  view.data = points.data();
  view.size = points.size();
  view.metadata = makeMappingMetadata(seed);
  return view;
}

// Returns whether all public PointXYZINormal fields are identical.
bool pointsEqual(
    const PointCloudView::Point& lhs,
    const PointCloudView::Point& rhs) {
  return lhs.x == rhs.x &&
      lhs.y == rhs.y &&
      lhs.z == rhs.z &&
      lhs.intensity == rhs.intensity &&
      lhs.normal_x == rhs.normal_x &&
      lhs.normal_y == rhs.normal_y &&
      lhs.normal_z == rhs.normal_z &&
      lhs.curvature == rhs.curvature;
}

// Returns whether copied metadata retains every public field.
bool metadataEqual(
    const PointCloudMetadata& actual,
    const MappingCloudMetadata& expected) {
  return actual.sequence == expected.sequence &&
      actual.stamp == expected.stamp &&
      actual.frame_id == expected.frame_id &&
      actual.width == expected.width &&
      actual.height == expected.height &&
      actual.is_dense == expected.is_dense &&
      actual.sensor_origin == expected.sensor_origin &&
      actual.sensor_orientation == expected.sensor_orientation;
}

// Applies one five-bit requested-product mask to core configuration.
void selectProducts(
    std::uint8_t mask,
    FastLioOutputSelection& outputs) {
  outputs.undistorted_lidar = (mask & 0x01U) != 0;
  outputs.downsampled_lidar = (mask & 0x02U) != 0;
  outputs.undistorted_world = (mask & 0x04U) != 0;
  outputs.downsampled_world = (mask & 0x08U) != 0;
  outputs.undistorted_imu_body = (mask & 0x10U) != 0;
}

// Verifies one disabled, single, or combined product selection by value.
void verifyMaterializationMask(std::uint8_t mask) {
  FastLioCoreConfig config = makeValidCoreConfig();
  config.result_queue_capacity = 1;
  selectProducts(mask, config.outputs);
  ResultPool pool(config);
  FrameResultLease lease = pool.tryAcquire();
  require(static_cast<bool>(lease), "materialization slot unavailable");

  const ResultPoolTestSnapshot initial =
      ResultPoolTestAccess::snapshot(pool);
  MappingOutputRequest request =
      pool.mappingOutputRequest(lease);
  require(
      request.undistorted_world ==
              config.outputs.undistorted_world &&
          request.undistorted_imu_body ==
              config.outputs.undistorted_imu_body,
      "full-cloud mapping request differs from selection");

  std::array<std::vector<PointCloudView::Point>, 5> sources;
  for (std::size_t product = 0; product < sources.size(); ++product) {
    sources[product].push_back(
        makeProductPoint(static_cast<float>(product * 10)));
  }
  if (config.outputs.undistorted_world) {
    require(
        request.undistorted_world_destination.capacity >=
                kMaximumMappingSourcePoints &&
            request.undistorted_world_destination.data != nullptr,
        "world destination was not preallocated");
    request.undistorted_world_destination.data[0] =
        sources[2][0];
  }
  if (config.outputs.undistorted_imu_body) {
    require(
        request.undistorted_imu_body_destination.capacity >=
                kMaximumMappingSourcePoints &&
            request.undistorted_imu_body_destination.data != nullptr,
        "body destination was not preallocated");
    request.undistorted_imu_body_destination.data[0] =
        sources[4][0];
  }

  MappingResult mapping;
  mapping.status = MappingProcessStatus::kUpdated;
  mapping.fault = MappingFaultReason::kNone;
  mapping.output_eligible = true;
  mapping.propagation =
      MappingPropagationProof{3, 1.25, 1.5, 1.5};
  mapping.session_relative_lidar_begin_time_seconds = 0.25;
  mapping.pre_update_state.emplace();
  mapping.pre_update_state->position = {1.0, 2.0, 3.0};
  mapping.post_update_state.emplace();
  mapping.post_update_state->velocity = {4.0, 5.0, 6.0};
  mapping.current_odometry_covariance[7] = 9.0;
  mapping.statistics.effective_point_count = 11;
  mapping.timings.total_seconds = 0.75;
  mapping.undistorted_lidar =
      makeMappingView(sources[0], 10);
  mapping.downsampled_lidar =
      makeMappingView(sources[1], 11);
  mapping.undistorted_world =
      makeMappingView(sources[2], 12);
  if (config.outputs.undistorted_world) {
    mapping.undistorted_world.data =
        request.undistorted_world_destination.data;
    mapping.undistorted_world.size = 1;
  }
  mapping.downsampled_world =
      makeMappingView(sources[3], 13);
  mapping.undistorted_imu_body =
      makeMappingView(sources[4], 14);
  if (config.outputs.undistorted_imu_body) {
    mapping.undistorted_imu_body.data =
        request.undistorted_imu_body_destination.data;
    mapping.undistorted_imu_body.size = 1;
  }

  pool.materialize(lease, 9, 0.125, mapping);
  const FrameResult& result = *lease;
  require(
      result.session_id == 9 &&
          result.epoch_id == 3 &&
          result.lidar_begin_time_seconds == 1.25 &&
          result.lidar_end_time_seconds == 1.5 &&
          result.session_relative_lidar_begin_time_seconds == 0.25 &&
          result.pre_update_state.position ==
              std::array<double, 3>{1.0, 2.0, 3.0} &&
          result.post_update_state.velocity ==
              std::array<double, 3>{4.0, 5.0, 6.0} &&
          result.current_odometry_covariance[7] == 9.0 &&
          result.statistics.effective_point_count == 11 &&
          result.timings.preprocessing_seconds == 0.125 &&
          result.timings.total_seconds == 0.75,
      "materialized scalar result fields differ");

  const std::array<const PointCloudView*, 5> views{
      &result.undistorted_lidar,
      &result.downsampled_lidar,
      &result.undistorted_world,
      &result.downsampled_world,
      &result.undistorted_imu_body};
  for (std::size_t product = 0; product < views.size(); ++product) {
    const bool enabled = (mask & (1U << product)) != 0;
    require(
        enabled
            ? views[product]->size == 1 &&
                pointsEqual(
                    views[product]->data[0],
                    sources[product][0]) &&
                metadataEqual(
                    views[product]->metadata,
                    makeMappingMetadata(
                        static_cast<std::uint32_t>(10 + product)))
            : views[product]->empty() &&
                views[product]->data == nullptr,
        "requested product fields or disabled gate differ");
  }

  const ResultPoolTestSnapshot materialized =
      ResultPoolTestAccess::snapshot(pool);
  require(
      materialized.materialized_result_count == 1 &&
          materialized.minimum_point_capacity ==
              initial.minimum_point_capacity &&
          materialized.maximum_point_capacity ==
              initial.maximum_point_capacity,
      "materialization changed capacity or count");
  for (std::size_t product = 0; product < views.size(); ++product) {
    const std::uint64_t expected =
        (mask & (1U << product)) != 0 ? 1U : 0U;
    require(
        materialized.materialized_product_count[product] ==
                expected &&
            materialized.direct_product_count[product] ==
                ((product == 2 || product == 4)
                     ? expected
                     : 0U) &&
            materialized.copied_product_count[product] ==
                ((product == 2 || product == 4)
                     ? 0U
                     : expected),
        "product materialization path count differs");
  }
}

}  // namespace

// Verifies zero, every single product, and combined product materialization.
void verifyFastLioResultMaterialization() {
  verifyMaterializationMask(0x00U);
  for (std::uint8_t product = 0; product < 5; ++product) {
    verifyMaterializationMask(
        static_cast<std::uint8_t>(1U << product));
  }
  verifyMaterializationMask(0x15U);
  verifyMaterializationMask(0x1FU);
}
