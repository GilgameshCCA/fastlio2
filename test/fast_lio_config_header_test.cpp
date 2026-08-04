#include "fast_lio/core/fast_lio_config.hpp"

// Verifies public configuration defaults from a translation unit that includes
// no header other than the configuration module itself.
bool verifyFastLioConfigHeaderContract() {
  const fast_lio::core::FastLioCoreConfig config{};
  return !config.frontend.preprocessing.feature_enabled &&
      config.frontend.preprocessing.scan_lines == 4 &&
      config.frontend.preprocessing.blind == 0.01 &&
      config.frontend.preprocessing.point_filter_num == 1 &&
      config.result_queue_capacity == 4 &&
      config.mapping.maximum_published_map_nodes ==
          fast_lio::core::kDefaultMaximumPublishedMapNodes &&
      !config.outputs.undistorted_lidar &&
      !config.outputs.downsampled_lidar &&
      !config.outputs.undistorted_world &&
      !config.outputs.downsampled_world &&
      !config.outputs.undistorted_imu_body;
}
