#include "fast_lio_node.hpp"
#include "parameter_config.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

namespace {

using fast_lio::ros2::AdapterConfig;
using fast_lio::ros2::FastLioNode;
using fast_lio::ros2::adapterParameterNames;
using fast_lio::ros2::declareAndReadAdapterConfig;
using fast_lio::ros2::rejectRuntimeParameterChanges;

constexpr std::array<const char*, 32> kExpectedNames{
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

/**
 * Owns one process-wide rclcpp context for the parameter unit tests.
 */
class ParameterConfigTest : public ::testing::Test {
 protected:
  // Starts the test context before the first node is constructed.
  static void SetUpTestSuite() {
    int argc = 0;
    char** argv = nullptr;
    rclcpp::init(argc, argv);
  }

  // Stops the test context after every node and callback handle is gone.
  static void TearDownTestSuite() {
    rclcpp::shutdown();
  }
};

// Creates one isolated node with explicit parameter overrides.
std::shared_ptr<rclcpp::Node> makeNode(
    const std::vector<rclcpp::Parameter>& overrides = {}) {
  rclcpp::NodeOptions options;
  options.parameter_overrides(overrides);
  return std::make_shared<rclcpp::Node>("laserMapping", options);
}

// Returns one parameter type after requiring that the declaration exists.
rclcpp::ParameterType parameterType(
    const rclcpp::Node& node,
    const std::string& name) {
  return node.get_parameter(name).get_type();
}

// Verifies the exact 32 identity names, native types, and code defaults.
TEST_F(ParameterConfigTest, DeclaresIdentityNamesTypesAndDefaults) {
  auto node = makeNode();
  EXPECT_THROW(declareAndReadAdapterConfig(*node), std::invalid_argument);

  const auto& actual_names = adapterParameterNames();
  ASSERT_EQ(actual_names.size(), kExpectedNames.size());
  for (std::size_t index = 0; index < kExpectedNames.size(); ++index) {
    EXPECT_EQ(actual_names[index], kExpectedNames[index]);
    EXPECT_TRUE(node->has_parameter(kExpectedNames[index]));
  }

  for (const char* name : {
           "publish/path_en", "publish/scan_publish_en",
           "publish/dense_publish_en", "publish/scan_bodyframe_pub_en",
           "common/time_sync_en", "feature_extract_enable",
           "runtime_pos_log_enable", "mapping/extrinsic_est_en",
           "pcd_save/pcd_save_en"}) {
    EXPECT_EQ(parameterType(*node, name), rclcpp::ParameterType::PARAMETER_BOOL);
  }
  for (const char* name : {
           "max_iteration", "preprocess/lidar_type",
           "preprocess/scan_line", "point_filter_num",
           "pcd_save/interval"}) {
    EXPECT_EQ(
        parameterType(*node, name),
        rclcpp::ParameterType::PARAMETER_INTEGER);
  }
  for (const char* name : {
           "map_file_path", "common/lid_topic", "common/imu_topic",
           "common/output_directory"}) {
    EXPECT_EQ(
        parameterType(*node, name),
        rclcpp::ParameterType::PARAMETER_STRING);
  }
  for (const char* name : {
           "common/time_offset_lidar_to_imu", "filter_size_corner",
           "filter_size_surf", "filter_size_map", "cube_side_length",
           "mapping/det_range", "mapping/fov_degree", "mapping/gyr_cov",
           "mapping/acc_cov", "mapping/b_gyr_cov", "mapping/b_acc_cov",
           "preprocess/blind"}) {
    EXPECT_EQ(
        parameterType(*node, name),
        rclcpp::ParameterType::PARAMETER_DOUBLE);
  }
  EXPECT_EQ(
      parameterType(*node, "mapping/extrinsic_T"),
      rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY);
  EXPECT_EQ(
      parameterType(*node, "mapping/extrinsic_R"),
      rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY);

  EXPECT_TRUE(node->get_parameter("publish/path_en").as_bool());
  EXPECT_TRUE(node->get_parameter("publish/scan_publish_en").as_bool());
  EXPECT_TRUE(node->get_parameter("publish/dense_publish_en").as_bool());
  EXPECT_TRUE(node->get_parameter("publish/scan_bodyframe_pub_en").as_bool());
  EXPECT_EQ(node->get_parameter("max_iteration").as_int(), 4);
  EXPECT_TRUE(node->get_parameter("map_file_path").as_string().empty());
  EXPECT_EQ(node->get_parameter("common/lid_topic").as_string(), "/livox/lidar");
  EXPECT_EQ(node->get_parameter("common/imu_topic").as_string(), "/livox/imu");
  EXPECT_FALSE(node->get_parameter("common/time_sync_en").as_bool());
  EXPECT_DOUBLE_EQ(
      node->get_parameter("common/time_offset_lidar_to_imu").as_double(), 0.0);
  EXPECT_TRUE(
      node->get_parameter("common/output_directory").as_string().empty());
  EXPECT_DOUBLE_EQ(node->get_parameter("filter_size_corner").as_double(), 0.5);
  EXPECT_DOUBLE_EQ(node->get_parameter("filter_size_surf").as_double(), 0.5);
  EXPECT_DOUBLE_EQ(node->get_parameter("filter_size_map").as_double(), 0.5);
  EXPECT_DOUBLE_EQ(node->get_parameter("cube_side_length").as_double(), 200.0);
  EXPECT_DOUBLE_EQ(node->get_parameter("mapping/det_range").as_double(), 300.0);
  EXPECT_DOUBLE_EQ(node->get_parameter("mapping/fov_degree").as_double(), 180.0);
  EXPECT_DOUBLE_EQ(node->get_parameter("mapping/gyr_cov").as_double(), 0.1);
  EXPECT_DOUBLE_EQ(node->get_parameter("mapping/acc_cov").as_double(), 0.1);
  EXPECT_DOUBLE_EQ(node->get_parameter("mapping/b_gyr_cov").as_double(), 0.0001);
  EXPECT_DOUBLE_EQ(node->get_parameter("mapping/b_acc_cov").as_double(), 0.0001);
  EXPECT_DOUBLE_EQ(node->get_parameter("preprocess/blind").as_double(), 0.01);
  EXPECT_EQ(node->get_parameter("preprocess/lidar_type").as_int(), 1);
  EXPECT_EQ(node->get_parameter("preprocess/scan_line").as_int(), 16);
  EXPECT_EQ(node->get_parameter("point_filter_num").as_int(), 2);
  EXPECT_FALSE(node->get_parameter("feature_extract_enable").as_bool());
  EXPECT_FALSE(node->get_parameter("runtime_pos_log_enable").as_bool());
  EXPECT_TRUE(node->get_parameter("mapping/extrinsic_est_en").as_bool());
  EXPECT_FALSE(node->get_parameter("pcd_save/pcd_save_en").as_bool());
  EXPECT_EQ(node->get_parameter("pcd_save/interval").as_int(), 50);
  EXPECT_TRUE(node->get_parameter("mapping/extrinsic_T").as_double_array().empty());
  EXPECT_TRUE(node->get_parameter("mapping/extrinsic_R").as_double_array().empty());
}

// Verifies the installed launch YAML maps once into core and output values.
TEST_F(ParameterConfigTest, LoadsFrozenLaunchValues) {
  rclcpp::NodeOptions options;
  options.arguments({
      "--ros-args", "--params-file", FAST_LIO_ROS2_TEST_CONFIG_PATH});
  auto node = std::make_shared<rclcpp::Node>("laserMapping", options);
  const AdapterConfig config = declareAndReadAdapterConfig(*node);

  EXPECT_EQ(config.lidar_topic, "/livox/lidar");
  EXPECT_EQ(config.imu_topic, "/livox/imu");
  EXPECT_TRUE(config.runtime.output_directory.empty());
  EXPECT_FALSE(config.publication.path_enabled);
  EXPECT_TRUE(config.publication.scan_enabled);
  EXPECT_TRUE(config.publication.dense_enabled);
  EXPECT_TRUE(config.publication.body_scan_enabled);
  EXPECT_FALSE(config.runtime.pcd_enabled);
  EXPECT_EQ(config.runtime.pcd_interval, 50);
  EXPECT_EQ(config.core.result_queue_capacity, 4U);
  EXPECT_EQ(config.core.frontend.max_points_per_frame, 80000U);
  EXPECT_FALSE(config.core.frontend.self_sync_enabled);
  EXPECT_DOUBLE_EQ(
      config.core.frontend.fixed_lidar_to_imu_offset_seconds, 0.0);
  EXPECT_EQ(config.core.frontend.preprocessing.scan_lines, 4);
  EXPECT_DOUBLE_EQ(config.core.frontend.preprocessing.blind, 0.5);
  EXPECT_EQ(config.core.frontend.preprocessing.point_filter_num, 3);
  EXPECT_FALSE(config.core.frontend.preprocessing.feature_enabled);
  EXPECT_EQ(config.core.mapping.maximum_iterations, 3);
  EXPECT_DOUBLE_EQ(config.core.mapping.scan_voxel_leaf_size, 0.5);
  EXPECT_DOUBLE_EQ(config.core.mapping.map_voxel_leaf_size, 0.5);
  EXPECT_DOUBLE_EQ(config.core.mapping.local_map_cube_length, 1000.0);
  EXPECT_DOUBLE_EQ(config.core.mapping.detection_range, 100.0F);
  EXPECT_DOUBLE_EQ(config.core.mapping.field_of_view_degrees, 360.0);
  EXPECT_DOUBLE_EQ(config.core.mapping.gyroscope_covariance, 0.1);
  EXPECT_DOUBLE_EQ(config.core.mapping.accelerometer_covariance, 0.1);
  EXPECT_DOUBLE_EQ(config.core.mapping.gyroscope_bias_covariance, 0.0001);
  EXPECT_DOUBLE_EQ(config.core.mapping.accelerometer_bias_covariance, 0.0001);
  EXPECT_FALSE(config.core.mapping.estimate_extrinsics);
  EXPECT_EQ(
      config.core.mapping.lidar_to_imu_translation,
      (std::array<double, 3>{-0.011, -0.02329, 0.04412}));
  EXPECT_EQ(
      config.core.mapping.lidar_to_imu_rotation,
      (std::array<double, 9>{
          1.0, 0.0, 0.0,
          0.0, 1.0, 0.0,
          0.0, 0.0, 1.0}));
  EXPECT_TRUE(config.core.outputs.undistorted_world);
  EXPECT_FALSE(config.core.outputs.downsampled_world);
  EXPECT_TRUE(config.core.outputs.undistorted_imu_body);
}

// Verifies checked integer/float narrowing and adapter-owned range failures.
TEST_F(ParameterConfigTest, RejectsInvalidAdapterValues) {
  {
    auto node = makeNode({rclcpp::Parameter(
        "pcd_save/interval", std::int64_t{-1})});
    try {
      (void)declareAndReadAdapterConfig(*node);
      FAIL() << "negative PCD interval was accepted";
    } catch (const std::invalid_argument& error) {
      EXPECT_STREQ(
          error.what(),
          "pcd_save/interval must be in [1, 100]; -1 unbounded accumulation is unsupported in ROS 2");
    }
  }
  {
    auto node = makeNode({rclcpp::Parameter(
        "max_iteration", std::numeric_limits<std::int64_t>::max())});
    EXPECT_THROW(declareAndReadAdapterConfig(*node), std::invalid_argument);
  }
  {
    auto node = makeNode({rclcpp::Parameter(
        "mapping/det_range", std::numeric_limits<double>::max())});
    EXPECT_THROW(declareAndReadAdapterConfig(*node), std::invalid_argument);
  }
  {
    auto node = makeNode({rclcpp::Parameter(
        "preprocess/lidar_type", std::int64_t{2})});
    EXPECT_THROW(declareAndReadAdapterConfig(*node), std::invalid_argument);
  }
  {
    auto node = makeNode({rclcpp::Parameter(
        "mapping/extrinsic_T", std::vector<double>{0.0, 0.0})});
    EXPECT_THROW(declareAndReadAdapterConfig(*node), std::invalid_argument);
  }
  {
    auto node = makeNode({rclcpp::Parameter(
        "pcd_save/interval", std::int64_t{101})});
    EXPECT_THROW(declareAndReadAdapterConfig(*node), std::invalid_argument);
  }
  {
    auto node = makeNode({rclcpp::Parameter(
        "map_file_path", std::string{"map.pcd"})});
    EXPECT_THROW(declareAndReadAdapterConfig(*node), std::invalid_argument);
  }
  {
    auto node = makeNode({rclcpp::Parameter(
        "filter_size_corner", 0.25)});
    EXPECT_THROW(declareAndReadAdapterConfig(*node), std::invalid_argument);
  }
}

// Verifies invalid rotation aborts node construction before core start.
TEST_F(ParameterConfigTest, RejectsInvalidRotationBeforeCoreStart) {
  rclcpp::NodeOptions options;
  options.parameter_overrides({
      rclcpp::Parameter(
          "mapping/extrinsic_T", std::vector<double>{0.0, 0.0, 0.0}),
      rclcpp::Parameter(
          "mapping/extrinsic_R",
          std::vector<double>{
              0.0, 0.0, 0.0,
              0.0, 0.0, 0.0,
              0.0, 0.0, 0.0})});
  EXPECT_THROW(FastLioNode node(options), std::invalid_argument);
}

// Verifies all post-construction algorithm/output parameter writes are rejected.
TEST_F(ParameterConfigTest, RejectsRuntimeChanges) {
  rclcpp::NodeOptions options;
  options.arguments({
      "--ros-args", "--params-file", FAST_LIO_ROS2_TEST_CONFIG_PATH});
  auto node = std::make_shared<rclcpp::Node>("laserMapping", options);
  (void)declareAndReadAdapterConfig(*node);
  auto callback = node->add_on_set_parameters_callback(
      rejectRuntimeParameterChanges);

  const auto result = node->set_parameter(
      rclcpp::Parameter("max_iteration", std::int64_t{5}));
  EXPECT_FALSE(result.successful);
  EXPECT_EQ(result.reason, "FAST-LIO parameters are construction-only");
  EXPECT_EQ(node->get_parameter("max_iteration").as_int(), 3);
  EXPECT_NE(callback, nullptr);
}

}  // namespace
