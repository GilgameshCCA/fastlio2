#include "fast_lio/core/fast_lio_result.hpp"

#include <type_traits>

/**
 * Compile-only contract test for the single read-only field required by the
 * Phase 5 ROS 2 runtime-file adapter.
 *
 * The field is intentionally referenced before production implementation so
 * the migration-reference checkpoint has one deterministic, explicit red
 * test. This file is not registered in the default CTest suite while red.
 */
int main() {
  fast_lio::core::FrameResult result;
  static_assert(std::is_same<
                decltype(result.session_relative_lidar_begin_time_seconds),
                double>::value,
                "session-relative LiDAR begin time must be a double");
  return result.session_relative_lidar_begin_time_seconds >= 0.0 ? 0 : 1;
}
