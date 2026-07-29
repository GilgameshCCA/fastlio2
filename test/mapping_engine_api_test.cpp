#include "mapping_engine.hpp"

#include <stdexcept>
#include <string>
#include <type_traits>

namespace {

using fast_lio::core::MappingConfig;
using fast_lio::core::MappingEngine;
using fast_lio::core::MappingPointCloudView;
using fast_lio::core::MappingProcessStatus;
using fast_lio::core::MappingResult;

// Stops the API contract test with one precise diagnostic.
void require(bool condition, const std::string& message) {
  if (!condition) {
    throw std::runtime_error(message);
  }
}

}  // namespace

// Verifies the closed value API without depending on private implementation.
void verifyMappingEngineApiContract() {
  static_assert(!std::is_copy_constructible_v<MappingEngine>);
  static_assert(!std::is_copy_assignable_v<MappingEngine>);
  static_assert(std::is_same_v<
                MappingPointCloudView::Point,
                fast_lio::core::MeasurementGroup::Point>);

  const MappingConfig config;
  require(
      config.maximum_iterations > 0,
      "default mapping iterations must be positive");
  require(
      config.lidar_to_imu_rotation ==
          std::array<double, 9>{
              1.0, 0.0, 0.0,
              0.0, 1.0, 0.0,
              0.0, 0.0, 1.0},
      "default mapping extrinsic rotation changed");

  const MappingPointCloudView empty_view;
  require(empty_view.empty(), "default point view is not empty");
  require(
      empty_view.begin() == nullptr && empty_view.end() == nullptr,
      "empty point view exposes an invalid range");

  const MappingResult result;
  require(
      result.status == MappingProcessStatus::kFault &&
          !result.output_eligible &&
      !result.propagation.has_value(),
      "default mapping result is not a closed fault value");

  MappingEngine engine(config);
  const auto snapshot = engine.snapshot();
  require(
      !snapshot.map_initialized &&
          snapshot.map_total_point_count == 0 &&
          snapshot.map_valid_point_count == 0 &&
          snapshot.state.orientation_quaternion ==
              std::array<double, 4>{0.0, 0.0, 0.0, 1.0} &&
          snapshot.state.extrinsic_orientation_quaternion ==
              std::array<double, 4>{0.0, 0.0, 0.0, 1.0},
      "new mapping engine exposes unexpected map state");

  MappingConfig invalid = config;
  invalid.scan_voxel_leaf_size = 0.0;
  bool rejected = false;
  try {
    MappingEngine invalid_engine(invalid);
    (void)invalid_engine;
  } catch (const std::invalid_argument&) {
    rejected = true;
  }
  require(rejected, "invalid mapping configuration was accepted");
}
