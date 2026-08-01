#include "production_graph_e2e_support.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rcl_interfaces/msg/log.hpp>
#include <rclcpp/parameter_client.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include "fast_lio/core/fast_lio_core.hpp"
#include "production_graph_e2e_process.hpp"

namespace fast_lio {
namespace ros2 {
namespace test {
namespace {

using namespace std::chrono_literals;

constexpr auto kTimeout = 10s;

using graph_e2e::ChildProcess;
using graph_e2e::TemporaryRoot;

// Throws one concise failure without depending on production test seams.
void require(bool condition, const std::string& message) {
  if (!condition) {
    throw std::runtime_error(message);
  }
}

/** Thread-safe first-message capture for the seven observed output topics. */
struct OutputCapture {
  std::mutex mutex;
  std::condition_variable condition;
  std::optional<nav_msgs::msg::Odometry> odometry;
  std::optional<geometry_msgs::msg::TransformStamped> transform;
  std::optional<sensor_msgs::msg::PointCloud2> registered_cloud;
  std::optional<sensor_msgs::msg::PointCloud2> body_cloud;
  std::size_t odometry_count = 0;
  std::size_t transform_count = 0;
  std::size_t registered_cloud_count = 0;
  std::size_t body_cloud_count = 0;
  std::size_t effective_cloud_count = 0;
  std::size_t laser_map_count = 0;
  std::size_t path_count = 0;
  bool lidar_dds_loss_unknown_logged = false;
  bool imu_dds_loss_unknown_logged = false;
  bool input_rejection_logged = false;
};

/** Thread-safe owner of the first public reference result lease. */
class ReferenceCapture {
 public:
  // Retains only the first callback result and wakes the bounded waiter.
  void consume(core::FrameResultLease&& lease) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!lease_) {
      lease_.emplace(std::move(lease));
      condition_.notify_all();
    }
  }

  // Waits for and moves the first reference lease.
  core::FrameResultLease waitAndTake() {
    std::unique_lock<std::mutex> lock(mutex_);
    require(condition_.wait_for(lock, kTimeout, [this] {
      return lease_.has_value();
    }), "public-core reference result timed out");
    return std::move(*lease_);
  }

 private:
  std::mutex mutex_;
  std::condition_variable condition_;
  std::optional<core::FrameResultLease> lease_;
};

// Returns the public-core configuration selected by the child overrides.
core::FastLioCoreConfig makeReferenceConfig() {
  core::FastLioCoreConfig config;
  config.frontend.preprocessing = {false, 4, 0.01, 1};
  config.mapping.scan_voxel_leaf_size = 0.25;
  config.outputs.undistorted_world = true;
  config.outputs.undistorted_imu_body = true;
  config.result_queue_capacity = 4;
  return config;
}

// Converts exact nonnegative fixture seconds to a ROS stamp.
builtin_interfaces::msg::Time makeStamp(double seconds) {
  builtin_interfaces::msg::Time stamp;
  const double integral = std::floor(seconds);
  stamp.sec = static_cast<std::int32_t>(integral);
  stamp.nanosec = static_cast<std::uint32_t>(
      std::llround((seconds - integral) * 1.0e9));
  return stamp;
}

// Returns one ten-point fixed plane as both ROS and public-core input.
std::pair<livox_ros_driver2::msg::CustomMsg, core::Mid360Frame>
makeLidarInput(double timestamp) {
  livox_ros_driver2::msg::CustomMsg message;
  message.header.stamp = makeStamp(timestamp);
  core::Mid360Frame frame;
  frame.timestamp_seconds = timestamp;
  message.points.emplace_back();
  frame.points.emplace_back();
  for (int x = -1; x <= 1; ++x) {
    for (int y = -1; y <= 1; ++y) {
      livox_ros_driver2::msg::CustomPoint point;
      point.x = static_cast<float>(x);
      point.y = static_cast<float>(y);
      point.z = 1.0F;
      point.reflectivity = static_cast<std::uint8_t>(
          (x + 1) * 3 + y + 2);
      point.tag = 0x10;
      message.points.push_back(point);
      frame.points.push_back(core::Mid360Point{
          point.x, point.y, point.z, point.reflectivity,
          point.tag, point.line, point.offset_time});
    }
  }
  message.point_num = static_cast<std::uint32_t>(message.points.size());
  return {std::move(message), std::move(frame)};
}

// Returns one finite native-unit IMU value as ROS and public-core input.
std::pair<sensor_msgs::msg::Imu, core::ImuSample>
makeImuInput(double timestamp) {
  sensor_msgs::msg::Imu message;
  message.header.stamp = makeStamp(timestamp);
  message.linear_acceleration.z = 1.0;
  return {
      std::move(message),
      core::ImuSample{timestamp, {0.0, 0.0, 1.0}, {0.0, 0.0, 0.0}}};
}

// Waits until one predicate succeeds while also detecting early child exit.
template <typename Predicate>
void waitFor(
    ChildProcess& child,
    Predicate&& predicate,
    const std::string& failure) {
  const auto deadline = std::chrono::steady_clock::now() + kTimeout;
  while (!predicate()) {
    require(child.running(), "installed node exited before " + failure);
    require(std::chrono::steady_clock::now() < deadline, failure);
    std::this_thread::sleep_for(10ms);
  }
}

// Requires one graph endpoint's public type and portable negotiated QoS.
void requireEndpoint(
    const std::vector<rclcpp::TopicEndpointInfo>& endpoints,
    const std::string& type,
    rmw_qos_reliability_policy_t reliability,
    const std::string& topic) {
  require(endpoints.size() == 1U, "unexpected endpoint count for " + topic);
  const auto& endpoint = endpoints.front();
  const auto& qos = endpoint.qos_profile().get_rmw_qos_profile();
  require(endpoint.topic_type() == type, "unexpected type for " + topic);
  require(qos.reliability == reliability,
          "unexpected reliability for " + topic);
  require(qos.durability == RMW_QOS_POLICY_DURABILITY_VOLATILE,
          "unexpected durability for " + topic);
}

// Verifies installed node/entity names, topic types, and portable graph QoS.
void verifyGraph(const std::shared_ptr<rclcpp::Node>& node) {
  const auto names = node->get_node_names();
  require(std::find(names.begin(), names.end(), "/laserMapping") != names.end(),
          "installed laserMapping node was not discovered");
  requireEndpoint(
      node->get_subscriptions_info_by_topic("/livox/lidar"),
      "livox_ros_driver2/msg/CustomMsg",
      RMW_QOS_POLICY_RELIABILITY_RELIABLE,
      "/livox/lidar");
  requireEndpoint(
      node->get_subscriptions_info_by_topic("/livox/imu"),
      "sensor_msgs/msg/Imu",
      RMW_QOS_POLICY_RELIABILITY_RELIABLE,
      "/livox/imu");
  for (const auto* topic : {
           "/cloud_registered", "/cloud_registered_body",
           "/cloud_effected", "/Laser_map"}) {
    requireEndpoint(
        node->get_publishers_info_by_topic(topic),
        "sensor_msgs/msg/PointCloud2",
        RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT,
        topic);
  }
  requireEndpoint(
      node->get_publishers_info_by_topic("/Odometry"),
      "nav_msgs/msg/Odometry", RMW_QOS_POLICY_RELIABILITY_RELIABLE,
      "/Odometry");
  requireEndpoint(
      node->get_publishers_info_by_topic("/path"),
      "nav_msgs/msg/Path", RMW_QOS_POLICY_RELIABILITY_RELIABLE,
      "/path");
  requireEndpoint(
      node->get_publishers_info_by_topic("/tf"),
      "tf2_msgs/msg/TFMessage", RMW_QOS_POLICY_RELIABILITY_RELIABLE,
      "/tf");
}

// Returns the frozen 32 identity parameter names used by the migration.
const std::array<const char*, 32>& parameterNames() {
  static const std::array<const char*, 32> names{{
      "publish/path_en", "publish/scan_publish_en",
      "publish/dense_publish_en", "publish/scan_bodyframe_pub_en",
      "max_iteration", "map_file_path", "common/lid_topic",
      "common/imu_topic", "common/time_sync_en",
      "common/time_offset_lidar_to_imu", "common/output_directory",
      "filter_size_corner", "filter_size_surf", "filter_size_map",
      "cube_side_length", "mapping/det_range", "mapping/fov_degree",
      "mapping/gyr_cov", "mapping/acc_cov", "mapping/b_gyr_cov",
      "mapping/b_acc_cov", "preprocess/blind", "preprocess/lidar_type",
      "preprocess/scan_line", "point_filter_num",
      "feature_extract_enable", "runtime_pos_log_enable",
      "mapping/extrinsic_est_en", "pcd_save/pcd_save_en",
      "pcd_save/interval", "mapping/extrinsic_T",
      "mapping/extrinsic_R"}};
  return names;
}

// Verifies all identity names and one rejected runtime algorithm update.
std::pair<bool, bool> verifyParameters(
    const std::shared_ptr<rclcpp::Node>& node) {
  auto client = std::make_shared<rclcpp::AsyncParametersClient>(
      node, "/laserMapping");
  require(client->wait_for_service(kTimeout),
          "installed parameter services timed out");
  auto listed = client->list_parameters({}, 100U);
  require(listed.wait_for(kTimeout) == std::future_status::ready,
          "installed parameter list timed out");
  const auto result = listed.get();
  for (const auto* name : parameterNames()) {
    require(std::find(result.names.begin(), result.names.end(), name) !=
                result.names.end(),
            std::string("missing installed parameter ") + name);
  }
  auto changed = client->set_parameters(
      {rclcpp::Parameter("max_iteration", std::int64_t{5})});
  require(changed.wait_for(kTimeout) == std::future_status::ready,
          "runtime parameter rejection timed out");
  const auto dispositions = changed.get();
  const bool rejected = dispositions.size() == 1U &&
      !dispositions.front().successful;
  return {true, rejected};
}

// Creates all harness endpoints and records the first message on each topic.
void createHarnessEntities(
    const std::shared_ptr<rclcpp::Node>& node,
    const std::shared_ptr<OutputCapture>& capture,
    rclcpp::Publisher<livox_ros_driver2::msg::CustomMsg>::SharedPtr& lidar,
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr& imu,
    std::vector<rclcpp::SubscriptionBase::SharedPtr>& subscriptions) {
  lidar = node->create_publisher<livox_ros_driver2::msg::CustomMsg>(
      "/livox/lidar", rclcpp::QoS(rclcpp::KeepLast(4)).reliable());
  imu = node->create_publisher<sensor_msgs::msg::Imu>(
      "/livox/imu", rclcpp::QoS(rclcpp::KeepLast(256)).reliable());
  const auto cloud_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort();
  subscriptions.push_back(node->create_subscription<nav_msgs::msg::Odometry>(
      "/Odometry", rclcpp::QoS(10).reliable(),
      [capture](nav_msgs::msg::Odometry::ConstSharedPtr message) {
        std::lock_guard<std::mutex> lock(capture->mutex);
        ++capture->odometry_count;
        if (!capture->odometry) {
          capture->odometry = *message;
        }
        capture->condition.notify_all();
      }));
  subscriptions.push_back(node->create_subscription<tf2_msgs::msg::TFMessage>(
      "/tf", rclcpp::QoS(10).reliable(),
      [capture](tf2_msgs::msg::TFMessage::ConstSharedPtr message) {
        if (message->transforms.empty()) {
          return;
        }
        std::lock_guard<std::mutex> lock(capture->mutex);
        ++capture->transform_count;
        if (!capture->transform) {
          capture->transform = message->transforms.front();
        }
        capture->condition.notify_all();
      }));
  subscriptions.push_back(
      node->create_subscription<sensor_msgs::msg::PointCloud2>(
          "/cloud_registered", cloud_qos,
          [capture](sensor_msgs::msg::PointCloud2::ConstSharedPtr message) {
            std::lock_guard<std::mutex> lock(capture->mutex);
            ++capture->registered_cloud_count;
            if (!capture->registered_cloud) {
              capture->registered_cloud = *message;
            }
            capture->condition.notify_all();
          }));
  subscriptions.push_back(
      node->create_subscription<sensor_msgs::msg::PointCloud2>(
          "/cloud_registered_body", cloud_qos,
          [capture](sensor_msgs::msg::PointCloud2::ConstSharedPtr message) {
            std::lock_guard<std::mutex> lock(capture->mutex);
            ++capture->body_cloud_count;
            if (!capture->body_cloud) {
              capture->body_cloud = *message;
            }
            capture->condition.notify_all();
          }));
  subscriptions.push_back(
      node->create_subscription<sensor_msgs::msg::PointCloud2>(
          "/cloud_effected", cloud_qos,
          [capture](sensor_msgs::msg::PointCloud2::ConstSharedPtr) {
            std::lock_guard<std::mutex> lock(capture->mutex);
            ++capture->effective_cloud_count;
          }));
  subscriptions.push_back(
      node->create_subscription<sensor_msgs::msg::PointCloud2>(
          "/Laser_map", cloud_qos,
          [capture](sensor_msgs::msg::PointCloud2::ConstSharedPtr) {
            std::lock_guard<std::mutex> lock(capture->mutex);
            ++capture->laser_map_count;
          }));
  subscriptions.push_back(node->create_subscription<nav_msgs::msg::Path>(
      "/path", rclcpp::QoS(1).reliable(),
      [capture](nav_msgs::msg::Path::ConstSharedPtr) {
        std::lock_guard<std::mutex> lock(capture->mutex);
        ++capture->path_count;
      }));
  subscriptions.push_back(node->create_subscription<rcl_interfaces::msg::Log>(
      "/rosout", rclcpp::RosoutQoS(),
      [capture](rcl_interfaces::msg::Log::ConstSharedPtr message) {
        if (message->name != "laserMapping") {
          return;
        }
        std::lock_guard<std::mutex> lock(capture->mutex);
        const bool dds_unknown =
            message->msg.find("reason=dds_loss_unknown") !=
            std::string::npos;
        capture->lidar_dds_loss_unknown_logged =
            capture->lidar_dds_loss_unknown_logged ||
            (dds_unknown &&
             message->msg.find("subject=lidar") != std::string::npos);
        capture->imu_dds_loss_unknown_logged =
            capture->imu_dds_loss_unknown_logged ||
            (dds_unknown &&
             message->msg.find("subject=imu") != std::string::npos);
        capture->input_rejection_logged =
            capture->input_rejection_logged ||
            message->msg.find("reason=input_adapter_rejected") !=
                std::string::npos;
        capture->condition.notify_all();
      }));
}

// Sends the same fixed values to the public reference and installed DDS node.
core::FrameResultLease replayFixedInput(
    core::FastLioCore& reference,
    ReferenceCapture& reference_capture,
    const rclcpp::Publisher<livox_ros_driver2::msg::CustomMsg>::SharedPtr& lidar,
    const rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr& imu) {
  for (std::size_t index = 0; index < 16U; ++index) {
    const double timestamp = static_cast<double>(index) * 0.01;
    auto lidar_input = makeLidarInput(timestamp);
    require(reference.pushLidar(std::move(lidar_input.second)).status ==
                core::InputStatus::kAccepted,
            "public-core reference rejected LiDAR");
    lidar->publish(lidar_input.first);
    std::this_thread::sleep_for(10ms);

    auto imu_input = makeImuInput(timestamp);
    require(reference.pushImu(imu_input.second).status ==
                core::InputStatus::kAccepted,
            "public-core reference rejected IMU");
    imu->publish(imu_input.first);
    std::this_thread::sleep_for(10ms);
  }
  return reference_capture.waitAndTake();
}

// Copies captured output values and zero-data counters into final evidence.
void copyCapture(
    const std::shared_ptr<OutputCapture>& capture,
    InstalledGraphEvidence& evidence) {
  std::lock_guard<std::mutex> lock(capture->mutex);
  require(capture->odometry && capture->transform &&
              capture->registered_cloud && capture->body_cloud,
          "installed output capture was incomplete");
  evidence.odometry_count = capture->odometry_count;
  evidence.transform_count = capture->transform_count;
  evidence.registered_cloud_count = capture->registered_cloud_count;
  evidence.body_cloud_count = capture->body_cloud_count;
  evidence.effective_cloud_count = capture->effective_cloud_count;
  evidence.laser_map_count = capture->laser_map_count;
  evidence.path_count = capture->path_count;
  evidence.lidar_dds_loss_unknown_logged =
      capture->lidar_dds_loss_unknown_logged;
  evidence.imu_dds_loss_unknown_logged =
      capture->imu_dds_loss_unknown_logged;
  evidence.input_rejection_logged = capture->input_rejection_logged;
  evidence.odometry = *capture->odometry;
  evidence.transform = *capture->transform;
  evidence.registered_cloud = *capture->registered_cloud;
  evidence.body_cloud = *capture->body_cloud;
}

// Returns true once all four mandatory output messages have arrived.
bool outputComplete(const std::shared_ptr<OutputCapture>& capture) {
  std::lock_guard<std::mutex> lock(capture->mutex);
  return capture->odometry && capture->transform &&
      capture->registered_cloud && capture->body_cloud;
}

// Returns true after both unknown-evidence and rejection logs are observed.
bool diagnosticLogsComplete(const std::shared_ptr<OutputCapture>& capture) {
  std::lock_guard<std::mutex> lock(capture->mutex);
  return capture->lidar_dds_loss_unknown_logged &&
      capture->imu_dds_loss_unknown_logged &&
      capture->input_rejection_logged;
}

}  // namespace

// Runs one installed child node and deterministic DDS input/output replay.
InstalledGraphEvidence runInstalledProductionGraph(
    const std::filesystem::path& node_executable,
    const std::filesystem::path& config_path) {
  TemporaryRoot output_root;
  auto context = std::make_shared<rclcpp::Context>();
  int argc = 0;
  char** argv = nullptr;
  context->init(argc, argv);
  rclcpp::NodeOptions options;
  options.context(context);
  auto node = std::make_shared<rclcpp::Node>("phase5_e2e_harness", options);
  auto capture = std::make_shared<OutputCapture>();
  rclcpp::Publisher<livox_ros_driver2::msg::CustomMsg>::SharedPtr lidar;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions;
  createHarnessEntities(node, capture, lidar, imu, subscriptions);

  rclcpp::ExecutorOptions executor_options;
  executor_options.context = context;
  rclcpp::executors::SingleThreadedExecutor executor(executor_options);
  executor.add_node(node);
  std::thread spinner([&executor] { executor.spin(); });
  ChildProcess child(node_executable, config_path, output_root.path());

  InstalledGraphEvidence evidence;
  try {
    waitFor(child, [&node] {
      const auto names = node->get_node_names();
      return std::find(names.begin(), names.end(), "/laserMapping") !=
              names.end() &&
          node->count_subscribers("/livox/lidar") == 1U &&
          node->count_subscribers("/livox/imu") == 1U &&
          node->count_publishers("/Odometry") == 1U &&
          node->count_publishers("/tf") == 1U;
    }, "installed ROS graph discovery timed out");
    verifyGraph(node);
    evidence.graph_verified = true;
    const auto parameter_evidence = verifyParameters(node);
    evidence.parameters_verified = parameter_evidence.first;
    evidence.runtime_update_rejected = parameter_evidence.second;

    ReferenceCapture reference_capture;
    core::FastLioCore reference(makeReferenceConfig());
    require(reference.setResultCallback(
                [&reference_capture](core::FrameResultLease&& lease) {
                  reference_capture.consume(std::move(lease));
                }) &&
                reference.setEventCallback([](const core::ControlEvent&) {}) &&
                reference.start().status == core::StartStatus::kSuccess,
            "public-core reference could not start");
    evidence.reference = replayFixedInput(
        reference, reference_capture, lidar, imu);
    waitFor(child, [&capture] { return outputComplete(capture); },
            "installed output messages timed out");
    livox_ros_driver2::msg::CustomMsg rejected;
    rejected.header.stamp = makeStamp(1.0);
    rejected.point_num = 1U;
    lidar->publish(rejected);
    waitFor(child, [&capture] { return diagnosticLogsComplete(capture); },
            "installed diagnostic logs timed out");
    std::this_thread::sleep_for(100ms);
    reference.stop();
    copyCapture(capture, evidence);
    evidence.child_exit_code = child.interruptAndWait();
  } catch (...) {
    executor.cancel();
    spinner.join();
    context->shutdown("production graph e2e failure");
    throw;
  }

  executor.cancel();
  spinner.join();
  context->shutdown("production graph e2e complete");
  return evidence;
}

}  // namespace test
}  // namespace ros2
}  // namespace fast_lio
