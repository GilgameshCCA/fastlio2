#include "parameter_config.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>

namespace fast_lio {
namespace ros2 {
namespace {

constexpr std::array<std::string_view, 32> kParameterNames{
    "publish/path_en",
    "publish/scan_publish_en",
    "publish/dense_publish_en",
    "publish/scan_bodyframe_pub_en",
    "max_iteration",
    "map_file_path",
    "common/lid_topic",
    "common/imu_topic",
    "common/time_sync_en",
    "common/time_offset_lidar_to_imu",
    "common/output_directory",
    "filter_size_corner",
    "filter_size_surf",
    "filter_size_map",
    "cube_side_length",
    "mapping/det_range",
    "mapping/fov_degree",
    "mapping/gyr_cov",
    "mapping/acc_cov",
    "mapping/b_gyr_cov",
    "mapping/b_acc_cov",
    "preprocess/blind",
    "preprocess/lidar_type",
    "preprocess/scan_line",
    "point_filter_num",
    "feature_extract_enable",
    "runtime_pos_log_enable",
    "mapping/extrinsic_est_en",
    "pcd_save/pcd_save_en",
    "pcd_save/interval",
    "mapping/extrinsic_T",
    "mapping/extrinsic_R",
};

// Narrows one ROS 2 INTEGER only after proving target int representability.
int checkedInt(std::int64_t value, const char* name) {
  if (value < std::numeric_limits<int>::min() ||
      value > std::numeric_limits<int>::max()) {
    throw std::invalid_argument(
        std::string(name) + " is outside the target int range");
  }
  return static_cast<int>(value);
}

// Narrows the legacy float parameter after finite/range validation.
float checkedFloat(double value, const char* name) {
  const double maximum = std::numeric_limits<float>::max();
  if (!std::isfinite(value) || value < -maximum || value > maximum) {
    throw std::invalid_argument(
        std::string(name) + " is outside the finite target float range");
  }
  return static_cast<float>(value);
}

// Copies one exact-length ROS 2 double array into fixed core storage.
template <std::size_t Size>
std::array<double, Size> checkedArray(
    const std::vector<double>& values,
    const char* name) {
  if (values.size() != Size) {
    throw std::invalid_argument(
        std::string(name) + " must contain exactly " +
        std::to_string(Size) + " values");
  }
  std::array<double, Size> result{};
  std::copy(values.begin(), values.end(), result.begin());
  return result;
}

// Validates the adapter-owned finite PCD segmentation interval.
int checkedPcdInterval(std::int64_t value) {
  const int interval = checkedInt(value, "pcd_save/interval");
  if (interval < 1 || interval > 100) {
    if (interval == -1) {
      throw PcdIntervalOutOfRange(
          "pcd_save/interval must be in [1, 100]; -1 unbounded "
          "accumulation is unsupported in ROS 2");
    }
    throw PcdIntervalOutOfRange(
        "pcd_save/interval must be in [1, 100]");
  }
  return interval;
}

}  // namespace

// Retains the precise bounded-policy explanation for the caller.
PcdIntervalOutOfRange::PcdIntervalOutOfRange(const std::string& message)
    : std::invalid_argument(message) {}

// Returns the frozen order used by tests and construction-time declarations.
const std::array<std::string_view, 32>& adapterParameterNames() {
  return kParameterNames;
}

// Declares each identity name once and builds the fixed module configurations.
AdapterConfig declareAndReadAdapterConfig(rclcpp::Node& node) {
  AdapterConfig config{};
  config.publication.path_enabled =
      node.declare_parameter<bool>("publish/path_en", true);
  config.publication.scan_enabled =
      node.declare_parameter<bool>("publish/scan_publish_en", true);
  config.publication.dense_enabled =
      node.declare_parameter<bool>("publish/dense_publish_en", true);
  config.publication.body_scan_enabled =
      node.declare_parameter<bool>("publish/scan_bodyframe_pub_en", true);
  config.core.mapping.maximum_iterations = checkedInt(
      node.declare_parameter<std::int64_t>("max_iteration", 4),
      "max_iteration");
  const std::string map_file_path =
      node.declare_parameter<std::string>("map_file_path", "");
  if (!map_file_path.empty()) {
    throw std::invalid_argument(
        "map_file_path is unsupported and must remain empty");
  }
  config.lidar_topic = node.declare_parameter<std::string>(
      "common/lid_topic", "/livox/lidar");
  config.imu_topic = node.declare_parameter<std::string>(
      "common/imu_topic", "/livox/imu");
  config.core.frontend.self_sync_enabled =
      node.declare_parameter<bool>("common/time_sync_en", false);
  config.core.frontend.fixed_lidar_to_imu_offset_seconds =
      node.declare_parameter<double>(
          "common/time_offset_lidar_to_imu", 0.0);
  config.runtime.output_directory =
      node.declare_parameter<std::string>("common/output_directory", "");
  const double corner_filter_size =
      node.declare_parameter<double>("filter_size_corner", 0.5);
  if (corner_filter_size != 0.5) {
    throw std::invalid_argument(
        "filter_size_corner is unsupported and must remain 0.5");
  }
  config.core.mapping.scan_voxel_leaf_size =
      node.declare_parameter<double>("filter_size_surf", 0.5);
  config.core.mapping.map_voxel_leaf_size =
      node.declare_parameter<double>("filter_size_map", 0.5);
  config.core.mapping.local_map_cube_length =
      node.declare_parameter<double>("cube_side_length", 200.0);
  config.core.mapping.detection_range = checkedFloat(
      node.declare_parameter<double>("mapping/det_range", 300.0),
      "mapping/det_range");
  config.core.mapping.field_of_view_degrees =
      node.declare_parameter<double>("mapping/fov_degree", 180.0);
  config.core.mapping.gyroscope_covariance =
      node.declare_parameter<double>("mapping/gyr_cov", 0.1);
  config.core.mapping.accelerometer_covariance =
      node.declare_parameter<double>("mapping/acc_cov", 0.1);
  config.core.mapping.gyroscope_bias_covariance =
      node.declare_parameter<double>("mapping/b_gyr_cov", 0.0001);
  config.core.mapping.accelerometer_bias_covariance =
      node.declare_parameter<double>("mapping/b_acc_cov", 0.0001);
  config.core.frontend.preprocessing.blind =
      node.declare_parameter<double>("preprocess/blind", 0.01);
  const int lidar_type = checkedInt(
      node.declare_parameter<std::int64_t>("preprocess/lidar_type", 1),
      "preprocess/lidar_type");
  config.core.frontend.preprocessing.scan_lines = checkedInt(
      node.declare_parameter<std::int64_t>("preprocess/scan_line", 16),
      "preprocess/scan_line");
  config.core.frontend.preprocessing.point_filter_num = checkedInt(
      node.declare_parameter<std::int64_t>("point_filter_num", 2),
      "point_filter_num");
  config.core.frontend.preprocessing.feature_enabled =
      node.declare_parameter<bool>("feature_extract_enable", false);
  config.runtime.position_log_enabled =
      node.declare_parameter<bool>("runtime_pos_log_enable", false);
  config.core.mapping.estimate_extrinsics =
      node.declare_parameter<bool>("mapping/extrinsic_est_en", true);
  config.runtime.pcd_enabled =
      node.declare_parameter<bool>("pcd_save/pcd_save_en", false);
  config.runtime.pcd_interval = checkedPcdInterval(
      node.declare_parameter<std::int64_t>("pcd_save/interval", 50));
  const auto translation_values =
      node.declare_parameter<std::vector<double>>(
          "mapping/extrinsic_T", std::vector<double>{});
  const auto rotation_values =
      node.declare_parameter<std::vector<double>>(
          "mapping/extrinsic_R", std::vector<double>{});

  config.core.mapping.lidar_to_imu_translation = checkedArray<3>(
      translation_values, "mapping/extrinsic_T");
  config.core.mapping.lidar_to_imu_rotation = checkedArray<9>(
      rotation_values, "mapping/extrinsic_R");

  if (lidar_type != 1) {
    throw std::invalid_argument(
        "preprocess/lidar_type must be 1 for Mid-360");
  }

  config.core.result_queue_capacity = 4;
  config.core.outputs.undistorted_world =
      (config.publication.scan_enabled &&
       config.publication.dense_enabled) ||
      config.runtime.pcd_enabled;
  config.core.outputs.downsampled_world =
      config.publication.scan_enabled &&
      !config.publication.dense_enabled;
  config.core.outputs.undistorted_imu_body =
      config.publication.scan_enabled &&
      config.publication.body_scan_enabled;
  return config;
}

// Returns the stable rejection used by the node's on-set callback.
rcl_interfaces::msg::SetParametersResult rejectRuntimeParameterChanges(
    const std::vector<rclcpp::Parameter>& parameters) {
  (void)parameters;
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = false;
  result.reason = "FAST-LIO parameters are construction-only";
  return result;
}

}  // namespace ros2
}  // namespace fast_lio
