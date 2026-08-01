#include "fast_lio_node.hpp"

#include <exception>
#include <memory>

#include <rclcpp/rclcpp.hpp>

// Runs the minimal no-input ROS 2 node until its context is canceled.
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  int exit_code = 0;
  try {
    auto node = std::make_shared<fast_lio::ros2::FastLioNode>();
    rclcpp::spin(node);
    node->stop();
    if (!node->successful()) {
      exit_code = 1;
    }
  } catch (const std::exception& error) {
    RCLCPP_FATAL(
        rclcpp::get_logger("laserMapping"),
        "FAST-LIO ROS 2 startup failed: %s",
        error.what());
    exit_code = 1;
  }
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return exit_code;
}
