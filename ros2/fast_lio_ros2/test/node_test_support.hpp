#ifndef FAST_LIO_ROS2_NODE_TEST_SUPPORT_HPP
#define FAST_LIO_ROS2_NODE_TEST_SUPPORT_HPP

#include <filesystem>
#include <vector>

#include <rclcpp/rclcpp.hpp>

namespace fast_lio {
namespace ros2 {
namespace test {

/** Exact temporary runtime-output root owned by one node test. */
class NodeTestRoot {
 public:
  // Creates one unique absolute directory below the system temporary root.
  NodeTestRoot();

  // Removes only the exact directory created by this object.
  ~NodeTestRoot();

  NodeTestRoot(const NodeTestRoot&) = delete;
  NodeTestRoot& operator=(const NodeTestRoot&) = delete;

  // Returns the absolute output root used in parameter overrides.
  const std::filesystem::path& path() const noexcept;

 private:
  std::filesystem::path path_;
};

// Creates and initializes one context isolated from the process default.
rclcpp::Context::SharedPtr makeNodeTestContext();

// Creates installed-YAML options plus bounded test output overrides.
rclcpp::NodeOptions makeNodeTestOptions(
    const rclcpp::Context::SharedPtr& context,
    const NodeTestRoot& root,
    std::vector<rclcpp::Parameter> extra_overrides = {});

}  // namespace test
}  // namespace ros2
}  // namespace fast_lio

#endif  // FAST_LIO_ROS2_NODE_TEST_SUPPORT_HPP
