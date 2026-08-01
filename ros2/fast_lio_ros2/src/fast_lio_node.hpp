#ifndef FAST_LIO_ROS2_FAST_LIO_NODE_HPP
#define FAST_LIO_ROS2_FAST_LIO_NODE_HPP

#include <atomic>
#include <functional>
#include <memory>
#include <mutex>

#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "fast_lio/core/fast_lio_core.hpp"
#include "output_worker.hpp"
#include "parameter_config.hpp"

namespace fast_lio {
namespace ros2 {

class ProductionOutputSink;
class RosOutputPublisher;
class RuntimeLogSink;

/**
 * Production ROS 2 owner of the installed core and thin adapter modules.
 *
 * Construction reads the 32 parameters, validates the unstarted core before
 * runtime-file side effects, creates the fixed output channel/publishers and
 * subscriptions, then starts exactly one output worker after all resources are
 * ready. Input callbacks only compose a pure message adapter, one public core
 * push, and one fixed diagnostic update. A fault completion disables input and
 * closes this node's context; stop() performs the later ordered join.
 *
 * Example:
 *   auto node = std::make_shared<fast_lio::ros2::FastLioNode>(options);
 *   rclcpp::spin(node);
 *   node->stop();
 *
 * The node does not implement conversion, queues, sink ordering, Path/PCD,
 * logging policy, or algorithm state. Other modules must not access its owned
 * core/channel internals or call input handlers outside ROS subscriptions.
 */
class FastLioNode final : public rclcpp::Node {
 public:
  /** Construction-only seam for deterministic core-start rollback tests. */
  using CoreStartFunction =
      std::function<core::StartResult(core::FastLioCore&)>;

  // Constructs the complete production adapter named laserMapping.
  explicit FastLioNode(
      const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

  // Uses one supplied core-start operation after normal resource creation.
  FastLioNode(
      const rclcpp::NodeOptions& options,
      CoreStartFunction start_core);

  // Stops subscriptions, core, and output worker before member destruction.
  ~FastLioNode() override;

  // Performs the idempotent ordered shutdown; concurrent callers serialize.
  void stop() noexcept;

  // Copies the terminal output state after or during an orderly stop.
  TerminalSnapshot terminalSnapshot() const;

  // Returns true only after output completion without a consumer/source fault.
  bool successful() const;

 private:
  // Creates all production modules in rollback-safe dependency order.
  void initialize(CoreStartFunction start_core);

  // Stops every resource created after a successful core start attempt.
  void rollbackConstruction() noexcept;

  // Stops input and wakes spin after one non-successful output completion.
  void handleOutputCompletion(const TerminalSnapshot& terminal) noexcept;

  // Converts, pushes, and records one LiDAR callback outcome only.
  void handleLidarMessage(
      const livox_ros_driver2::msg::CustomMsg& message);

  // Converts, pushes, and records one IMU callback outcome only.
  void handleImuMessage(const sensor_msgs::msg::Imu& message);

  AdapterConfig config_{};
  std::shared_ptr<ShutdownLatch> shutdown_latch_;
  std::shared_ptr<OutputChannel> output_channel_;
  std::shared_ptr<RuntimeLogSink> log_sink_;
  std::shared_ptr<RosOutputPublisher> publisher_;
  std::unique_ptr<core::FastLioCore> core_;
  std::shared_ptr<ProductionOutputSink> output_sink_;
  std::unique_ptr<OutputWorker> output_worker_;
  rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr
      lidar_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscription_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr
      parameter_callback_;
  mutable std::mutex stop_mutex_;
  std::atomic<bool> accepting_input_{false};
  bool stopped_ = false;
};

}  // namespace ros2
}  // namespace fast_lio

#endif  // FAST_LIO_ROS2_FAST_LIO_NODE_HPP
