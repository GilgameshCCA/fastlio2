#include "fast_lio_node.hpp"

#include <memory>
#include <optional>
#include <stdexcept>
#include <utility>

#include "imu_message_adapter.hpp"
#include "mid360_message_adapter.hpp"
#include "production_output_sink.hpp"
#include "rclcpp_runtime_log_sink.hpp"
#include "ros_graph_contract.hpp"
#include "ros_output_publisher.hpp"
#include "runtime_output.hpp"

namespace fast_lio {
namespace ros2 {
namespace {

// Invokes the production core startup operation.
core::StartResult startCore(core::FastLioCore& core) {
  return core.start();
}

// Copies adapter policy into the serial runtime-output construction contract.
RuntimeOutputOptions makeRuntimeOptions(
    const AdapterConfig& config,
    const builtin_interfaces::msg::Time& node_start_time) {
  RuntimeOutputOptions options;
  options.output_directory = config.runtime.output_directory;
  options.path_enabled = config.publication.path_enabled;
  options.scan_enabled = config.publication.scan_enabled;
  options.body_scan_enabled = config.publication.body_scan_enabled;
  options.position_log_enabled = config.runtime.position_log_enabled;
  options.pcd_enabled = config.runtime.pcd_enabled;
  options.pcd_interval = config.runtime.pcd_interval;
  options.path_header_stamp = node_start_time;
  return options;
}

// Copies publication gates used by side-effect-free message conversion.
ResultMessageSelection makeMessageSelection(const AdapterConfig& config) {
  return {
      config.publication.scan_enabled,
      config.publication.dense_enabled,
      config.publication.body_scan_enabled};
}

}  // namespace

// Delegates production construction to the rollback-testable path.
FastLioNode::FastLioNode(const rclcpp::NodeOptions& options)
    : FastLioNode(options, startCore) {}

// Uses one supplied core-start operation after normal resource creation.
FastLioNode::FastLioNode(
    const rclcpp::NodeOptions& options,
    CoreStartFunction start_core)
    : rclcpp::Node("laserMapping", options) {
  initialize(std::move(start_core));
}

// Stops subscriptions, core, and output worker before member destruction.
FastLioNode::~FastLioNode() {
  stop();
}

// Creates all production modules in rollback-safe dependency order.
void FastLioNode::initialize(CoreStartFunction start_core) {
  RclcppRuntimeLogSink construction_log(get_logger());
  try {
    config_ = declareAndReadAdapterConfig(*this);
  } catch (const PcdIntervalOutOfRange&) {
    emitConstructionLog(
        construction_log, ConstructionLogFailure::kPcdIntervalOutOfRange);
    throw;
  } catch (...) {
    emitConstructionLog(
        construction_log, ConstructionLogFailure::kConfigurationInvalid);
    throw;
  }

  log_sink_ = std::make_shared<RclcppRuntimeLogSink>(get_logger());
  try {
    core_ = std::make_unique<core::FastLioCore>(config_.core);
  } catch (...) {
    emitConstructionLog(
        *log_sink_, ConstructionLogFailure::kConfigurationInvalid);
    throw;
  }

  RuntimeOutputStatus runtime_status =
      RuntimeOutputStatus::kInvalidConfiguration;
  std::unique_ptr<RuntimeOutput> runtime_output = RuntimeOutput::create(
      makeRuntimeOptions(
          config_, static_cast<builtin_interfaces::msg::Time>(now())),
      makeNativeRuntimeFileFactory(),
      runtime_status);
  if (!runtime_output) {
    emitConstructionLog(
        *log_sink_, ConstructionLogFailure::kOutputDirectoryFailed);
    throw std::runtime_error("FAST-LIO runtime output construction failed");
  }

  shutdown_latch_ = std::make_shared<ShutdownLatch>();
  output_channel_ = std::make_shared<OutputChannel>();
  publisher_ = makeRosOutputPublisher(*this, shutdown_latch_);
  if (!registerOutputChannelCallbacks(*core_, output_channel_)) {
    emitConstructionLog(
        *log_sink_, ConstructionLogFailure::kCoreStartFailed);
    throw std::runtime_error("FAST-LIO core callbacks were rejected");
  }

  output_sink_ = std::make_shared<ProductionOutputSink>(
      std::move(runtime_output),
      makeMessageSelection(config_),
      publisher_,
      log_sink_,
      *core_,
      output_channel_);
  output_worker_ = std::make_unique<OutputWorker>(
      output_channel_,
      output_sink_,
      [this](const TerminalSnapshot& terminal) {
        handleOutputCompletion(terminal);
      });
  if (!start_core ||
      start_core(*core_).status != core::StartStatus::kSuccess) {
    emitConstructionLog(
        *log_sink_, ConstructionLogFailure::kCoreStartFailed);
    rollbackConstruction();
    throw std::runtime_error("FAST-LIO core startup failed");
  }

  try {
    accepting_input_.store(true, std::memory_order_release);
    lidar_subscription_ =
        create_subscription<livox_ros_driver2::msg::CustomMsg>(
            config_.lidar_topic,
            graph_contract::lidarInputQos(),
            [this](
                livox_ros_driver2::msg::CustomMsg::ConstSharedPtr message) {
              handleLidarMessage(*message);
            });
    imu_subscription_ = create_subscription<sensor_msgs::msg::Imu>(
        config_.imu_topic,
        graph_contract::imuInputQos(),
        [this](sensor_msgs::msg::Imu::ConstSharedPtr message) {
          handleImuMessage(*message);
        });
    parameter_callback_ = add_on_set_parameters_callback(
        rejectRuntimeParameterChanges);
    if (!output_worker_->start()) {
      throw std::runtime_error("FAST-LIO output worker startup failed");
    }
  } catch (...) {
    rollbackConstruction();
    throw;
  }
}

// Stops input and wakes spin after one non-successful output completion.
void FastLioNode::handleOutputCompletion(
    const TerminalSnapshot& terminal) noexcept {
  if (terminal.success || !shutdown_latch_) {
    return;
  }
  shutdown_latch_->requestNodeShutdown();
  accepting_input_.store(false, std::memory_order_release);
  try {
    const auto context = get_node_base_interface()->get_context();
    if (context && context->is_valid()) {
      context->shutdown("FAST-LIO output terminated with a fault");
    }
  } catch (...) {
    // The immutable terminal snapshot remains the process failure source.
  }
}

// Stops every resource created after a successful core start attempt.
void FastLioNode::rollbackConstruction() noexcept {
  accepting_input_.store(false, std::memory_order_release);
  lidar_subscription_.reset();
  imu_subscription_.reset();
  if (core_) {
    core_->stop();
  }
  if (output_channel_) {
    output_channel_->closeInputs();
  }
  if (output_worker_) {
    output_worker_->closeAndJoin();
  }
}

// Converts, pushes, and records one LiDAR callback outcome only.
void FastLioNode::handleLidarMessage(
    const livox_ros_driver2::msg::CustomMsg& message) {
  if (!accepting_input_.load(std::memory_order_acquire)) {
    return;
  }
  core::Mid360Frame frame;
  const Mid360ConversionStatus adapter_status =
      convertMid360Message(message, frame);
  std::optional<core::InputStatus> core_status;
  if (adapter_status == Mid360ConversionStatus::kAccepted &&
      accepting_input_.load(std::memory_order_acquire)) {
    core_status = core_->pushLidar(std::move(frame)).status;
  }
  output_channel_->updateLidarDiagnostics(adapter_status, core_status);
}

// Converts, pushes, and records one IMU callback outcome only.
void FastLioNode::handleImuMessage(const sensor_msgs::msg::Imu& message) {
  if (!accepting_input_.load(std::memory_order_acquire)) {
    return;
  }
  core::ImuSample sample;
  const ImuConversionStatus adapter_status =
      convertImuMessage(message, sample);
  std::optional<core::InputStatus> core_status;
  if (adapter_status == ImuConversionStatus::kAccepted &&
      accepting_input_.load(std::memory_order_acquire)) {
    core_status = core_->pushImu(sample).status;
  }
  output_channel_->updateImuDiagnostics(adapter_status, core_status);
}

// Performs the idempotent ordered shutdown; concurrent callers serialize.
void FastLioNode::stop() noexcept {
  std::lock_guard<std::mutex> lock(stop_mutex_);
  if (stopped_) {
    return;
  }
  if (get_node_base_interface()->get_context()->is_valid() &&
      shutdown_latch_) {
    shutdown_latch_->requestNodeShutdown();
  }
  accepting_input_.store(false, std::memory_order_release);
  lidar_subscription_.reset();
  imu_subscription_.reset();
  if (core_) {
    core_->stop();
  }
  if (output_worker_) {
    output_worker_->closeAndJoin();
  } else if (output_channel_) {
    output_channel_->closeInputs();
  }
  stopped_ = true;
}

// Copies the terminal output state after or during an orderly stop.
TerminalSnapshot FastLioNode::terminalSnapshot() const {
  return output_worker_ ? output_worker_->terminalSnapshot()
                        : TerminalSnapshot{};
}

// Returns true only after output completion without a consumer/source fault.
bool FastLioNode::successful() const {
  const TerminalSnapshot terminal = terminalSnapshot();
  return terminal.finished && terminal.success;
}

}  // namespace ros2
}  // namespace fast_lio
