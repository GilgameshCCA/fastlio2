#include "node_test_support.hpp"

#include <atomic>
#include <cstdint>
#include <string>
#include <utility>

namespace fast_lio {
namespace ros2 {
namespace test {

// Creates one unique absolute directory below the system temporary root.
NodeTestRoot::NodeTestRoot() {
  static std::atomic<std::uint64_t> next_id{0};
  path_ = std::filesystem::temp_directory_path() /
      ("fast_lio_node_test_" + std::to_string(next_id.fetch_add(1)));
  std::filesystem::create_directories(path_);
  path_ = std::filesystem::absolute(path_);
}

// Removes only the exact directory created by this object.
NodeTestRoot::~NodeTestRoot() {
  std::error_code error;
  std::filesystem::remove_all(path_, error);
}

// Returns the absolute output root used in parameter overrides.
const std::filesystem::path& NodeTestRoot::path() const noexcept {
  return path_;
}

// Creates and initializes one context isolated from the process default.
rclcpp::Context::SharedPtr makeNodeTestContext() {
  auto context = std::make_shared<rclcpp::Context>();
  int argc = 0;
  char** argv = nullptr;
  context->init(argc, argv);
  return context;
}

// Creates installed-YAML options plus bounded test output overrides.
rclcpp::NodeOptions makeNodeTestOptions(
    const rclcpp::Context::SharedPtr& context,
    const NodeTestRoot& root,
    std::vector<rclcpp::Parameter> extra_overrides) {
  rclcpp::NodeOptions options;
  options.context(context);
  options.arguments({
      "--ros-args", "--params-file", FAST_LIO_ROS2_TEST_CONFIG_PATH});
  std::vector<rclcpp::Parameter> overrides{
      rclcpp::Parameter("common/output_directory", root.path().string()),
      rclcpp::Parameter("pcd_save/pcd_save_en", false)};
  for (auto& parameter : extra_overrides) {
    overrides.push_back(std::move(parameter));
  }
  options.parameter_overrides(std::move(overrides));
  return options;
}

}  // namespace test
}  // namespace ros2
}  // namespace fast_lio
