#include "fast_lio_node.hpp"
#include "node_test_support.hpp"

#include <memory>

#include <rclcpp/rclcpp.hpp>

// Runs the production node until a public-input map-capacity fault closes it.
int main() {
  fast_lio::ros2::test::NodeTestRoot root;
  const auto context = fast_lio::ros2::test::makeNodeTestContext();
  auto node = std::make_shared<fast_lio::ros2::FastLioNode>(
      fast_lio::ros2::test::makeFaultNodeTestOptions(context, root),
      fast_lio::ros2::test::startCoreWithMapCapacityFault);
  rclcpp::ExecutorOptions executor_options;
  executor_options.context = context;
  rclcpp::executors::SingleThreadedExecutor executor(executor_options);
  executor.add_node(node);
  executor.spin();
  node->stop();
  const bool successful = node->successful();
  executor.remove_node(node);
  node.reset();
  return successful ? 0 : 1;
}
