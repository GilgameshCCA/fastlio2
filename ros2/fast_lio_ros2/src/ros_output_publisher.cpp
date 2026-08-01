#include "ros_output_publisher.hpp"

#include <memory>
#include <utility>

#include <tf2_ros/transform_broadcaster.h>

#include "ros_graph_contract.hpp"
#include "ros_output_publisher_internal.hpp"

namespace fast_lio {
namespace ros2 {
namespace {

/** Concrete six-publisher plus TF boundary with checked cancellation. */
class RclcppOutputPublisher final : public RosOutputPublisher {
 public:
  // Creates all frozen application publishers and the additional TF entity.
  RclcppOutputPublisher(
      rclcpp::Node& node,
      std::shared_ptr<ShutdownLatch> shutdown_latch)
      : shutdown_latch_(std::move(shutdown_latch)),
        context_(node.get_node_base_interface()->get_context()) {
    registered_cloud_ = node.create_publisher<sensor_msgs::msg::PointCloud2>(
        "/cloud_registered", graph_contract::cloudOutputQos());
    body_cloud_ = node.create_publisher<sensor_msgs::msg::PointCloud2>(
        "/cloud_registered_body", graph_contract::cloudOutputQos());
    effective_cloud_ = node.create_publisher<sensor_msgs::msg::PointCloud2>(
        "/cloud_effected", graph_contract::cloudOutputQos());
    laser_map_ = node.create_publisher<sensor_msgs::msg::PointCloud2>(
        "/Laser_map", graph_contract::cloudOutputQos());
    odometry_ = node.create_publisher<nav_msgs::msg::Odometry>(
        "/Odometry", graph_contract::odometryOutputQos());
    path_ = node.create_publisher<nav_msgs::msg::Path>(
        "/path", graph_contract::pathOutputQos());
    transform_ = std::make_unique<tf2_ros::TransformBroadcaster>(
        node, graph_contract::transformOutputQos());
  }

  // Publishes one retained-result Odometry value.
  SinkOutcome publishOdometry(
      const nav_msgs::msg::Odometry& message) noexcept override {
    return publishChecked([this, &message] { odometry_->publish(message); });
  }

  // Broadcasts one retained-result dynamic transform.
  SinkOutcome publishTransform(
      const geometry_msgs::msg::TransformStamped& message) noexcept override {
    return publishChecked(
        [this, &message] { transform_->sendTransform(message); });
  }

  // Publishes one selected world-frame registered cloud.
  SinkOutcome publishRegisteredCloud(
      const sensor_msgs::msg::PointCloud2& message) noexcept override {
    return publishChecked(
        [this, &message] { registered_cloud_->publish(message); });
  }

  // Publishes one selected IMU-body-frame registered cloud.
  SinkOutcome publishBodyCloud(
      const sensor_msgs::msg::PointCloud2& message) noexcept override {
    return publishChecked([this, &message] { body_cloud_->publish(message); });
  }

  // Publishes one already bounded Path value.
  SinkOutcome publishPath(
      const nav_msgs::msg::Path& message) noexcept override {
    return publishChecked([this, &message] { path_->publish(message); });
  }

  // Classifies the current monotonic latch/context state without publishing.
  std::optional<CancellationReason>
  cancellationReason() const noexcept override {
    return shutdown_latch_->classify(context_ && context_->is_valid());
  }

 private:
  // Executes one middleware call with frozen pre/post cancellation checks.
  template <typename Publish>
  SinkOutcome publishChecked(Publish&& publish) noexcept {
    return detail::publishChecked(
        *shutdown_latch_,
        [this] { return context_ && context_->is_valid(); },
        std::forward<Publish>(publish));
  }

  std::shared_ptr<ShutdownLatch> shutdown_latch_;
  rclcpp::Context::SharedPtr context_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr
      registered_cloud_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr body_cloud_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr effective_cloud_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr laser_map_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> transform_;
};

}  // namespace

// Creates the exact ROS graph publication surface or throws on construction.
std::shared_ptr<RosOutputPublisher> makeRosOutputPublisher(
    rclcpp::Node& node,
    std::shared_ptr<ShutdownLatch> shutdown_latch) {
  return std::make_shared<RclcppOutputPublisher>(
      node, std::move(shutdown_latch));
}

}  // namespace ros2
}  // namespace fast_lio
