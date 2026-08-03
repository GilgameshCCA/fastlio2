#ifndef FAST_LIO_ROS2_NODE_TEST_SUPPORT_HPP
#define FAST_LIO_ROS2_NODE_TEST_SUPPORT_HPP

#include <filesystem>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "fast_lio/core/fast_lio_core.hpp"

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

// Creates deterministic mapping options used by real-core fault process tests.
rclcpp::NodeOptions makeFaultNodeTestOptions(
    const rclcpp::Context::SharedPtr& context,
    const NodeTestRoot& root);

// Starts the real core and fills its adapter event FIFO before worker start.
core::StartResult startCoreWithEventOverflow(core::FastLioCore& core);

// Starts the real core and drives its public map to the configured hard limit.
core::StartResult startCoreWithMapCapacityFault(core::FastLioCore& core);

}  // namespace test
}  // namespace ros2
}  // namespace fast_lio

#endif  // FAST_LIO_ROS2_NODE_TEST_SUPPORT_HPP
