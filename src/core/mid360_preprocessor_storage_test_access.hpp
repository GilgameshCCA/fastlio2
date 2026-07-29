#ifndef FAST_LIO_CORE_MID360_PREPROCESSOR_STORAGE_TEST_ACCESS_HPP
#define FAST_LIO_CORE_MID360_PREPROCESSOR_STORAGE_TEST_ACCESS_HPP

#ifndef FAST_LIO_SENSOR_FRONTEND_TESTING
#error "mid360 preprocessor storage access is available only to frontend tests"
#endif

#include <cstddef>
#include <vector>

#include "fast_lio/core/mid360_preprocessor.hpp"

namespace fast_lio {
namespace core {

/**
 * Read-only logical-size and capacity copy of reusable preprocessing storage.
 *
 * The snapshot covers the owned scratch PointCloud/vector containers reused
 * by successive process() calls. It deliberately excludes the caller-owned
 * input and output clouds, local temporaries, and storage moved downstream.
 */
struct Mid360PreprocessorStorageSnapshot {
  // Current logical size and retained capacity of the full-point scratch cloud.
  std::size_t full_size;
  std::size_t full_capacity;
  // Current logical size and retained capacity of the per-line PCL vector.
  std::size_t scan_outer_size;
  std::size_t scan_outer_capacity;
  // Current logical size and retained capacity of the per-line type vector.
  std::size_t type_outer_size;
  std::size_t type_outer_capacity;
  // Per-line logical sizes and retained PCL point-vector capacities.
  std::vector<std::size_t> scan_sizes;
  std::vector<std::size_t> scan_capacities;
  // Per-line logical sizes and retained point-type vector capacities.
  std::vector<std::size_t> type_sizes;
  std::vector<std::size_t> type_capacities;
};

/**
 * Test-only reader for reusable Mid360Preprocessor scratch storage.
 *
 * Example:
 *   const auto snapshot =
 *       Mid360PreprocessorTestAccess::snapshot(preprocessor);
 *
 * This non-installed reader returns copies only. Tests must not use it as a
 * runtime diagnostics API or infer total allocation counts from capacities.
 */
class Mid360PreprocessorTestAccess {
 public:
  // Returns logical sizes and capacities without changing preprocessing state.
  static Mid360PreprocessorStorageSnapshot snapshot(
      const Mid360Preprocessor& preprocessor) {
    Mid360PreprocessorStorageSnapshot result{};
    result.full_size = preprocessor.full_points_.size();
    result.full_capacity = preprocessor.full_points_.points.capacity();
    result.scan_outer_size = preprocessor.scan_points_.size();
    result.scan_outer_capacity = preprocessor.scan_points_.capacity();
    result.type_outer_size = preprocessor.point_types_.size();
    result.type_outer_capacity = preprocessor.point_types_.capacity();
    result.scan_sizes.reserve(result.scan_outer_size);
    result.scan_capacities.reserve(result.scan_outer_size);
    result.type_sizes.reserve(result.type_outer_size);
    result.type_capacities.reserve(result.type_outer_size);
    for (const Mid360Preprocessor::PointCloud& scan :
         preprocessor.scan_points_) {
      result.scan_sizes.push_back(scan.size());
      result.scan_capacities.push_back(scan.points.capacity());
    }
    for (const std::vector<Mid360Preprocessor::PointInfo>& types :
         preprocessor.point_types_) {
      result.type_sizes.push_back(types.size());
      result.type_capacities.push_back(types.capacity());
    }
    return result;
  }
};

}  // namespace core
}  // namespace fast_lio

#endif  // FAST_LIO_CORE_MID360_PREPROCESSOR_STORAGE_TEST_ACCESS_HPP
