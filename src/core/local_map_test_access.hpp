#ifndef FAST_LIO_CORE_LOCAL_MAP_TEST_ACCESS_HPP
#define FAST_LIO_CORE_LOCAL_MAP_TEST_ACCESS_HPP

#include "local_map.hpp"

namespace fast_lio {
namespace core {

// Test-only locations immediately after real ikd-Tree insertion calls.
enum class LocalMapInsertFaultPoint {
  kNone,
  kAfterDownsampledAdd,
  kAfterDirectAdd,
  kCapacityAfterDownsampledAdd,
};

/**
 * Test-only copied inspection for frozen ikd-Tree equivalence fixtures.
 *
 * Production code must not include this header. It never exposes nodes,
 * mutable storage, or references whose lifetime crosses the call.
 */
class LocalMapTestAccess {
 public:
  // Rebuilds from any nonempty point count for direct legacy tree fixtures.
  static void rebuildUnchecked(
      LocalMap& map,
      const mapping::PointVector& points);

  // Copies all current valid points without exposing the tree's PCL storage.
  static mapping::PointVector copyValidPoints(LocalMap& map);

  // Reports whether the owned tree still has a selected or detached rebuild.
  static bool rebuildActive(LocalMap& map);

  // Makes the next statistics call observe an unavailable valid-count sample.
  static void makeNextValidPointCountUnavailable(LocalMap& map);

  // Fails once after the downsampled insertion bucket reaches ikd-Tree.
  static void failNextInsertAfterDownsampledAdd(LocalMap& map);

  // Fails once after the direct insertion bucket reaches ikd-Tree.
  static void failNextInsertAfterDirectAdd(LocalMap& map);

  // Fails with map capacity after the first bucket has already mutated.
  static void failNextInsertCapacityAfterDownsampledAdd(LocalMap& map);

  // Fills the real fixed rebuild log without starting a rebuild.
  static bool fillRebuildLog(LocalMap& map, std::size_t operation_count);

  // Overflows the real fixed rebuild log and latches its capacity fault.
  static void faultRebuildLog(LocalMap& map);
};

}  // namespace core
}  // namespace fast_lio

#endif  // FAST_LIO_CORE_LOCAL_MAP_TEST_ACCESS_HPP
