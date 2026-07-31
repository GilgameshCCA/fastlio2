#include "fast_lio_config_validation.hpp"

#include <array>
#include <limits>
#include <stdexcept>

namespace fast_lio {
namespace core {
namespace detail {
namespace {

// Returns whether multiplying two sizes is representable.
bool productFits(
    std::size_t lhs,
    std::size_t rhs,
    std::size_t& product) noexcept {
  if (lhs != 0 &&
      rhs > std::numeric_limits<std::size_t>::max() / lhs) {
    return false;
  }
  product = lhs * rhs;
  return true;
}

// Counts point products whose fixed storage is requested.
std::size_t selectedProductCount(
    const FastLioOutputSelection& outputs) noexcept {
  const std::array<bool, 5> selected{
      outputs.undistorted_lidar,
      outputs.downsampled_lidar,
      outputs.undistorted_world,
      outputs.downsampled_world,
      outputs.undistorted_imu_body};
  std::size_t count = 0;
  for (bool value : selected) {
    count += value ? 1U : 0U;
  }
  return count;
}

}  // namespace

// Rejects invalid integrated values and fixed-result-pool arithmetic.
void validateFastLioCoreConfig(const FastLioCoreConfig& config) {
  validateSensorFrontendConfig(config.frontend);
  validateMappingConfig(config.mapping);
  if (config.frontend.max_points_per_frame >
      kMaximumMappingSourcePoints) {
    throw std::invalid_argument(
        "frontend point capacity exceeds mapping source capacity");
  }
  if (config.result_queue_capacity == 0 ||
      config.result_queue_capacity >
          std::numeric_limits<std::size_t>::max() -
              kResultPoolExtraSlots) {
    throw std::invalid_argument(
        "result queue capacity is zero or overflows Q+2");
  }

  const std::size_t slot_count =
      config.result_queue_capacity + kResultPoolExtraSlots;
  std::size_t point_count = 0;
  std::size_t point_storage_bytes = 0;
  if (!productFits(
          slot_count,
          selectedProductCount(config.outputs),
          point_count) ||
      !productFits(
          point_count,
          kMaximumMappingSourcePoints,
          point_count) ||
      !productFits(
          point_count,
          sizeof(MeasurementGroup::Point),
          point_storage_bytes)) {
    throw std::invalid_argument(
        "fixed result point storage size overflows");
  }
  (void)point_storage_bytes;
}

}  // namespace detail
}  // namespace core
}  // namespace fast_lio
