#ifndef FAST_LIO_CORE_MAPPING_ENGINE_TEST_ACCESS_HPP
#define FAST_LIO_CORE_MAPPING_ENGINE_TEST_ACCESS_HPP

#include "imu_processor.hpp"
#include "mapping_engine.hpp"

namespace fast_lio {
namespace core {

/**
 * Narrow build-tree seam for deterministic late map-commit fault testing.
 *
 * The access class can arm one exception after either real map-insertion
 * bucket and can copy supplied standalone filter values through production
 * result conversions. It does not expose mutable filter/map/scratch values
 * and exists only when the mapping library is compiled with
 * FAST_LIO_MAPPING_ENGINE_TESTING. Production code must not include this
 * header or use it as a recovery/control API.
 */
class MappingEngineTestAccess {
 public:
  // Fails once after the downsampled insertion bucket mutates the tree.
  static void failNextMapCommitAfterDownsampledAdd(
      MappingEngine& engine);

  // Fails once after the direct insertion bucket mutates the tree.
  static void failNextMapCommitAfterDirectAdd(
      MappingEngine& engine);

  // Fails once with capacity after the downsampled bucket mutates the tree.
  static void failNextMapCapacityAfterDownsampledAdd(
      MappingEngine& engine);

  // Latches the real fixed logger fault before the next process result.
  static void faultMapCapacity(MappingEngine& engine);

  // Rebuilds the private map from a deterministic distinct-point count.
  static void rebuildMapWithDistinctPoints(
      MappingEngine& engine,
      std::size_t point_count);

  // Copies one supplied IKFoM state through the production result conversion.
  static MappingStateSnapshot snapshotState(const state_ikfom& state);

  // Copies one filter's current covariance through the ROS output conversion.
  static std::array<double, 36> snapshotOdometryCovariance(
      const ImuFilter& filter);
};

}  // namespace core
}  // namespace fast_lio

#endif  // FAST_LIO_CORE_MAPPING_ENGINE_TEST_ACCESS_HPP
