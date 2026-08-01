#include "production_output_sink.hpp"
#include "ros_output_publisher.hpp"

#include <gtest/gtest.h>

#include <filesystem>
#include <memory>
#include <string>
#include <vector>

#include "fast_lio_node.hpp"
#include "node_test_support.hpp"
#include "ros_graph_contract.hpp"

namespace {

using fast_lio::ros2::FastLioNode;
using fast_lio::ros2::TerminationKind;
using fast_lio::ros2::test::NodeTestRoot;
using fast_lio::ros2::test::makeNodeTestContext;
using fast_lio::ros2::test::makeNodeTestOptions;

// Returns the only local subscription endpoint for one frozen input topic.
const rclcpp::TopicEndpointInfo& requireSubscription(
    const std::shared_ptr<FastLioNode>& node,
    const std::string& topic,
    std::vector<rclcpp::TopicEndpointInfo>& storage) {
  storage = node->get_subscriptions_info_by_topic(topic);
  EXPECT_EQ(storage.size(), 1U) << topic;
  return storage.front();
}

// Returns the only local publisher endpoint for one frozen output topic.
const rclcpp::TopicEndpointInfo& requirePublisher(
    const std::shared_ptr<FastLioNode>& node,
    const std::string& topic,
    std::vector<rclcpp::TopicEndpointInfo>& storage) {
  storage = node->get_publishers_info_by_topic(topic);
  EXPECT_EQ(storage.size(), 1U) << topic;
  return storage.front();
}

// Verifies one graph endpoint's portable public type and negotiated QoS.
void expectGraphEndpoint(
    const rclcpp::TopicEndpointInfo& endpoint,
    const std::string& type,
    rmw_qos_reliability_policy_t reliability) {
  const auto& qos = endpoint.qos_profile().get_rmw_qos_profile();
  EXPECT_EQ(endpoint.topic_type(), type);
  EXPECT_EQ(qos.reliability, reliability);
  EXPECT_EQ(qos.durability, RMW_QOS_POLICY_DURABILITY_VOLATILE);
}

// Verifies one exact production QoS value including non-portable graph depth.
void expectConfiguredQos(
    const rclcpp::QoS& configured,
    rmw_qos_reliability_policy_t reliability,
    std::size_t depth) {
  const auto& qos = configured.get_rmw_qos_profile();
  EXPECT_EQ(qos.reliability, reliability);
  EXPECT_EQ(qos.durability, RMW_QOS_POLICY_DURABILITY_VOLATILE);
  EXPECT_EQ(qos.history, RMW_QOS_POLICY_HISTORY_KEEP_LAST);
  EXPECT_EQ(qos.depth, depth);
}

// Verifies complete graph construction, runtime files, and orderly teardown.
TEST(ProductionNodeTest, AssemblesFrozenEntitiesAndStopsSuccessfully) {
  NodeTestRoot root;
  const auto context = makeNodeTestContext();
  auto node = std::make_shared<FastLioNode>(
      makeNodeTestOptions(context, root));

  EXPECT_EQ(node->count_subscribers("/livox/lidar"), 1U);
  EXPECT_EQ(node->count_subscribers("/livox/imu"), 1U);
  EXPECT_EQ(node->count_publishers("/cloud_registered"), 1U);
  EXPECT_EQ(node->count_publishers("/cloud_registered_body"), 1U);
  EXPECT_EQ(node->count_publishers("/cloud_effected"), 1U);
  EXPECT_EQ(node->count_publishers("/Laser_map"), 1U);
  EXPECT_EQ(node->count_publishers("/Odometry"), 1U);
  EXPECT_EQ(node->count_publishers("/path"), 1U);
  EXPECT_EQ(node->count_publishers("/tf"), 1U);

  std::vector<rclcpp::TopicEndpointInfo> endpoint;
  expectGraphEndpoint(
      requireSubscription(node, "/livox/lidar", endpoint),
      "livox_ros_driver2/msg/CustomMsg",
      RMW_QOS_POLICY_RELIABILITY_RELIABLE);
  expectGraphEndpoint(
      requireSubscription(node, "/livox/imu", endpoint),
      "sensor_msgs/msg/Imu",
      RMW_QOS_POLICY_RELIABILITY_RELIABLE);
  for (const auto* topic : {
           "/cloud_registered", "/cloud_registered_body",
           "/cloud_effected", "/Laser_map"}) {
    expectGraphEndpoint(
        requirePublisher(node, topic, endpoint),
        "sensor_msgs/msg/PointCloud2",
        RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT);
  }
  expectGraphEndpoint(
      requirePublisher(node, "/Odometry", endpoint),
      "nav_msgs/msg/Odometry",
      RMW_QOS_POLICY_RELIABILITY_RELIABLE);
  expectGraphEndpoint(
      requirePublisher(node, "/path", endpoint),
      "nav_msgs/msg/Path",
      RMW_QOS_POLICY_RELIABILITY_RELIABLE);
  expectGraphEndpoint(
      requirePublisher(node, "/tf", endpoint),
      "tf2_msgs/msg/TFMessage",
      RMW_QOS_POLICY_RELIABILITY_RELIABLE);
  expectConfiguredQos(
      fast_lio::ros2::graph_contract::lidarInputQos(),
      RMW_QOS_POLICY_RELIABILITY_RELIABLE,
      4U);
  expectConfiguredQos(
      fast_lio::ros2::graph_contract::imuInputQos(),
      RMW_QOS_POLICY_RELIABILITY_RELIABLE,
      256U);
  expectConfiguredQos(
      fast_lio::ros2::graph_contract::cloudOutputQos(),
      RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT,
      1U);
  expectConfiguredQos(
      fast_lio::ros2::graph_contract::odometryOutputQos(),
      RMW_QOS_POLICY_RELIABILITY_RELIABLE,
      10U);
  expectConfiguredQos(
      fast_lio::ros2::graph_contract::pathOutputQos(),
      RMW_QOS_POLICY_RELIABILITY_RELIABLE,
      1U);
  expectConfiguredQos(
      fast_lio::ros2::graph_contract::transformOutputQos(),
      RMW_QOS_POLICY_RELIABILITY_RELIABLE,
      10U);
  EXPECT_TRUE(std::filesystem::is_regular_file(
      root.path() / "Log/mat_pre.txt"));
  EXPECT_TRUE(std::filesystem::is_regular_file(
      root.path() / "Log/mat_out.txt"));
  EXPECT_TRUE(std::filesystem::is_regular_file(
      root.path() / "Log/dbg.txt"));

  node->stop();
  const auto terminal = node->terminalSnapshot();
  EXPECT_TRUE(terminal.finished);
  EXPECT_TRUE(terminal.success);
  EXPECT_FALSE(terminal.consumer_faulted);
  EXPECT_TRUE(node->successful());
  EXPECT_EQ(terminal.completed_sink_mask, 7U);
  ASSERT_TRUE(terminal.primary_cause.has_value());
  EXPECT_EQ(
      terminal.primary_cause->kind,
      TerminationKind::kNodeRequested);
  node.reset();
  EXPECT_TRUE(context->shutdown("production assembly test complete"));
}

// Verifies context invalidation is preserved as a successful external cancel.
TEST(ProductionNodeTest, ClassifiesExternalContextShutdownAfterFinalFlush) {
  NodeTestRoot root;
  const auto context = makeNodeTestContext();
  auto node = std::make_shared<FastLioNode>(
      makeNodeTestOptions(context, root));

  ASSERT_TRUE(context->shutdown("external cancellation test"));
  node->stop();
  const auto terminal = node->terminalSnapshot();
  ASSERT_TRUE(terminal.primary_cause.has_value());
  EXPECT_EQ(
      terminal.primary_cause->kind,
      TerminationKind::kExternalContext);
  EXPECT_EQ(terminal.completed_sink_mask, 7U);
  EXPECT_FALSE(terminal.consumer_faulted);
  EXPECT_TRUE(terminal.success);
  EXPECT_TRUE(node->successful());
}

}  // namespace
