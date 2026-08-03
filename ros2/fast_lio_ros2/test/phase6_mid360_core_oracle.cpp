#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "fast_lio/core/fast_lio_core.hpp"
#include "imu_message_adapter.hpp"
#include "mid360_message_adapter.hpp"
#include "parameter_config.hpp"
#include "ros_graph_contract.hpp"

namespace {

using namespace std::chrono_literals;

/**
 * Test-only real-bag oracle over the installed public core contract.
 *
 * The node reuses production parameter and input-adapter boundaries, then
 * calls only FastLioCore public methods. Core callbacks copy fixed values into
 * pre-reserved memory and perform no I/O or ROS operation. Files are written
 * only after input is closed and the core worker has joined.
 *
 * This executable does not publish production output, copy FAST-LIO2 math,
 * inspect internal map objects, write the source bag, or provide a production
 * API. Its bounded records are valid only for the frozen Mid-360 acceptance
 * bag, whose expected output count is below kMaximumResults.
 */

constexpr std::size_t kMaximumResults = 900U;

/** Paths owned by one oracle process. */
struct Options {
  std::filesystem::path output_directory;
  std::filesystem::path ready_file;
};

/** Fixed copied evidence for one public frame result. */
struct ResultRecord {
  std::uint64_t session_id = 0;
  std::uint64_t epoch_id = 0;
  double lidar_begin_seconds = 0.0;
  double lidar_end_seconds = 0.0;
  double relative_begin_seconds = 0.0;
  fast_lio::core::StateSnapshot state;
  std::array<double, 36> odometry_covariance{};
  fast_lio::core::FrameStatistics statistics;
  fast_lio::core::FrameTimingStatistics timings;
  fast_lio::core::MapMemoryStatistics map_memory;
};

/** Bounded adapter and event observations written in the final summary. */
struct OracleCounters {
  std::uint64_t lidar_messages = 0;
  std::uint64_t imu_messages = 0;
  std::uint64_t lidar_adapter_rejected = 0;
  std::uint64_t imu_adapter_rejected = 0;
  std::uint64_t lidar_core_not_accepted = 0;
  std::uint64_t imu_core_not_accepted = 0;
  std::uint64_t session_started = 0;
  std::uint64_t session_interrupted = 0;
  std::uint64_t imu_initialized = 0;
  std::uint64_t terminal_fault = 0;
};

// Rejects missing or unknown application arguments after ROS arguments leave.
Options parseOptions(const std::vector<std::string>& arguments) {
  Options options;
  for (std::size_t index = 1U; index < arguments.size(); ++index) {
    if (index + 1U >= arguments.size()) {
      throw std::runtime_error("phase-six oracle option has no value");
    }
    const std::string& name = arguments[index];
    const std::string& value = arguments[++index];
    if (name == "--output-directory") {
      options.output_directory = value;
    } else if (name == "--ready-file") {
      options.ready_file = value;
    } else {
      throw std::runtime_error("unknown phase-six oracle option");
    }
  }
  if (options.output_directory.empty() || options.ready_file.empty()) {
    throw std::runtime_error("phase-six oracle paths are required");
  }
  return options;
}

// Writes one numeric std::array without allocating an intermediate value.
template <std::size_t Size>
void writeArray(
    std::ostream& output,
    const std::array<double, Size>& values) {
  output << '[';
  for (std::size_t index = 0U; index < Size; ++index) {
    if (index != 0U) {
      output << ',';
    }
    output << values[index];
  }
  output << ']';
}

// Returns whether one public map snapshot obeys all installed value bounds.
bool mapMemoryWithinBounds(
    const fast_lio::core::MapMemoryStatistics& memory) {
  return memory.live_nodes_limit > 0U &&
      memory.rebuild_log_operations_limit > 0U &&
      memory.live_nodes ==
          memory.published_nodes + memory.rebuild_candidate_nodes +
              memory.detached_old_pending_delete_nodes &&
      memory.live_nodes <= memory.live_nodes_high_water &&
      memory.live_nodes_high_water <= memory.live_nodes_limit &&
      memory.rebuild_log_operations <=
          memory.rebuild_log_operations_high_water &&
      memory.rebuild_log_operations_high_water <=
          memory.rebuild_log_operations_limit;
}

/** Single-executor input owner and public-core result recorder. */
class CoreOracleNode final : public rclcpp::Node {
 public:
  // Reads production parameters, starts the public core, and subscribes input.
  explicit CoreOracleNode(Options options)
      : rclcpp::Node("laserMapping"), options_(std::move(options)) {
    results_.reserve(kMaximumResults);
    fast_lio::ros2::AdapterConfig config =
        fast_lio::ros2::declareAndReadAdapterConfig(*this);
    core_ = std::make_unique<fast_lio::core::FastLioCore>(config.core);
    if (!core_->setResultCallback(
            [this](fast_lio::core::FrameResultLease&& lease) {
              recordResult(std::move(lease));
            }) ||
        !core_->setEventCallback(
            [this](const fast_lio::core::ControlEvent& event) {
              recordEvent(event);
            })) {
      throw std::runtime_error("phase-six oracle callbacks were rejected");
    }
    if (core_->start().status != fast_lio::core::StartStatus::kSuccess) {
      throw std::runtime_error("phase-six oracle core failed to start");
    }
    lidar_subscription_ =
        create_subscription<livox_ros_driver2::msg::CustomMsg>(
            config.lidar_topic,
            fast_lio::ros2::graph_contract::lidarInputQos(),
            [this](livox_ros_driver2::msg::CustomMsg::ConstSharedPtr message) {
              consumeLidar(*message);
            });
    imu_subscription_ = create_subscription<sensor_msgs::msg::Imu>(
        config.imu_topic,
        fast_lio::ros2::graph_contract::imuInputQos(),
        [this](sensor_msgs::msg::Imu::ConstSharedPtr message) {
          consumeImu(*message);
        });
  }

  // Stops input and the worker, then writes all bounded process evidence once.
  void stopAndWrite() {
    lidar_subscription_.reset();
    imu_subscription_.reset();
    core_->stop();
    const fast_lio::core::CoreState final_state = core_->state();
    writeResults();
    writeSummary(final_state);
  }

  // Creates the external readiness marker after subscriptions and core exist.
  void writeReadyFile() const {
    std::ofstream output(options_.ready_file);
    if (!output) {
      throw std::runtime_error("phase-six oracle ready file could not open");
    }
    output << "ready\n";
  }

 private:
  // Converts and submits one LiDAR message without retaining ROS storage.
  void consumeLidar(const livox_ros_driver2::msg::CustomMsg& message) {
    ++counters_.lidar_messages;
    fast_lio::core::Mid360Frame frame;
    if (fast_lio::ros2::convertMid360Message(message, frame) !=
        fast_lio::ros2::Mid360ConversionStatus::kAccepted) {
      ++counters_.lidar_adapter_rejected;
      return;
    }
    if (core_->pushLidar(std::move(frame)).status !=
        fast_lio::core::InputStatus::kAccepted) {
      ++counters_.lidar_core_not_accepted;
    }
  }

  // Converts and submits one IMU message without retaining ROS storage.
  void consumeImu(const sensor_msgs::msg::Imu& message) {
    ++counters_.imu_messages;
    fast_lio::core::ImuSample sample;
    if (fast_lio::ros2::convertImuMessage(message, sample) !=
        fast_lio::ros2::ImuConversionStatus::kAccepted) {
      ++counters_.imu_adapter_rejected;
      return;
    }
    if (core_->pushImu(sample).status !=
        fast_lio::core::InputStatus::kAccepted) {
      ++counters_.imu_core_not_accepted;
    }
  }

  // Copies one lease and public state snapshot into pre-reserved bounded memory.
  void recordResult(fast_lio::core::FrameResultLease&& lease) {
    if (!lease || results_.size() == kMaximumResults) {
      throw std::runtime_error("phase-six oracle result capacity exceeded");
    }
    ResultRecord record;
    record.session_id = lease->session_id;
    record.epoch_id = lease->epoch_id;
    record.lidar_begin_seconds = lease->lidar_begin_time_seconds;
    record.lidar_end_seconds = lease->lidar_end_time_seconds;
    record.relative_begin_seconds =
        lease->session_relative_lidar_begin_time_seconds;
    record.state = lease->post_update_state;
    record.odometry_covariance = lease->current_odometry_covariance;
    record.statistics = lease->statistics;
    record.timings = lease->timings;
    record.map_memory = core_->state().map_memory;
    if (!mapMemoryWithinBounds(record.map_memory)) {
      throw std::runtime_error(
          "phase-six oracle map-memory snapshot exceeded its bounds");
    }
    results_.push_back(std::move(record));
  }

  // Counts one closed public control-event alternative without side effects.
  void recordEvent(const fast_lio::core::ControlEvent& event) noexcept {
    if (std::holds_alternative<fast_lio::core::SessionStarted>(event)) {
      ++counters_.session_started;
    } else if (std::holds_alternative<
                   fast_lio::core::SessionInterrupted>(event)) {
      ++counters_.session_interrupted;
    } else if (std::holds_alternative<
                   fast_lio::core::ImuInitializationCompleted>(event)) {
      ++counters_.imu_initialized;
    } else {
      ++counters_.terminal_fault;
    }
  }

  // Serializes one result as stable numeric JSONL after the worker is joined.
  void writeResult(std::ostream& output, const ResultRecord& result,
                   std::size_t index) const {
    output << "{\"index\":" << index
           << ",\"session_id\":" << result.session_id
           << ",\"epoch_id\":" << result.epoch_id
           << ",\"lidar_begin_seconds\":" << result.lidar_begin_seconds
           << ",\"lidar_end_seconds\":" << result.lidar_end_seconds
           << ",\"relative_begin_seconds\":"
           << result.relative_begin_seconds << ",\"position\":";
    writeArray(output, result.state.position);
    output << ",\"rotation\":";
    writeArray(output, result.state.rotation);
    output << ",\"orientation\":";
    writeArray(output, result.state.orientation_quaternion);
    output << ",\"extrinsic_rotation\":";
    writeArray(output, result.state.extrinsic_rotation);
    output << ",\"extrinsic_orientation\":";
    writeArray(output, result.state.extrinsic_orientation_quaternion);
    output << ",\"extrinsic_translation\":";
    writeArray(output, result.state.extrinsic_translation);
    output << ",\"velocity\":";
    writeArray(output, result.state.velocity);
    output << ",\"gyroscope_bias\":";
    writeArray(output, result.state.gyroscope_bias);
    output << ",\"accelerometer_bias\":";
    writeArray(output, result.state.accelerometer_bias);
    output << ",\"gravity\":";
    writeArray(output, result.state.gravity);
    output << ",\"odometry_covariance\":";
    writeArray(output, result.odometry_covariance);
    output << ",\"state_covariance\":";
    writeArray(output, result.state.covariance);
    output << ",\"undistorted_point_count\":"
           << result.statistics.undistorted_point_count
           << ",\"total_seconds\":" << result.timings.total_seconds
           << ",\"map_total_points\":"
           << result.statistics.map_total_point_count
           << ",\"map_valid_points\":"
           << result.statistics.map_valid_point_count
           << ",\"published_nodes\":"
           << result.map_memory.published_nodes
           << ",\"live_nodes\":" << result.map_memory.live_nodes
           << ",\"live_nodes_high_water\":"
           << result.map_memory.live_nodes_high_water
           << ",\"rebuild_log_operations_high_water\":"
           << result.map_memory.rebuild_log_operations_high_water << "}\n";
  }

  // Writes the complete bounded result sequence with round-trip precision.
  void writeResults() const {
    std::ofstream output(options_.output_directory / "oracle_results.jsonl");
    if (!output) {
      throw std::runtime_error("phase-six oracle result file could not open");
    }
    output << std::setprecision(17);
    for (std::size_t index = 0U; index < results_.size(); ++index) {
      writeResult(output, results_[index], index);
    }
  }

  // Writes exact final counters and aggregate map/rebuild high-water values.
  void writeSummary(const fast_lio::core::CoreState& state) const {
    std::size_t published_high_water = 0U;
    std::size_t live_high_water = 0U;
    std::size_t live_limit = 0U;
    std::size_t rebuild_log_high_water = 0U;
    std::size_t rebuild_log_limit = 0U;
    double total_processing_seconds = 0.0;
    for (const ResultRecord& result : results_) {
      published_high_water = std::max(
          published_high_water, result.map_memory.published_nodes);
      live_high_water = std::max(
          live_high_water, result.map_memory.live_nodes_high_water);
      live_limit = std::max(
          live_limit, result.map_memory.live_nodes_limit);
      rebuild_log_high_water = std::max(
          rebuild_log_high_water,
          result.map_memory.rebuild_log_operations_high_water);
      rebuild_log_limit = std::max(
          rebuild_log_limit,
          result.map_memory.rebuild_log_operations_limit);
      total_processing_seconds += result.timings.total_seconds;
    }
    std::ofstream output(options_.output_directory / "oracle_summary.json");
    if (!output) {
      throw std::runtime_error("phase-six oracle summary could not open");
    }
    output << std::setprecision(17)
           << "{\n  \"lidar_messages\": " << counters_.lidar_messages
           << ",\n  \"imu_messages\": " << counters_.imu_messages
           << ",\n  \"lidar_adapter_rejected\": "
           << counters_.lidar_adapter_rejected
           << ",\n  \"imu_adapter_rejected\": "
           << counters_.imu_adapter_rejected
           << ",\n  \"lidar_core_not_accepted\": "
           << counters_.lidar_core_not_accepted
           << ",\n  \"imu_core_not_accepted\": "
           << counters_.imu_core_not_accepted
           << ",\n  \"result_count\": " << results_.size()
           << ",\n  \"session_started\": " << counters_.session_started
           << ",\n  \"session_interrupted\": "
           << counters_.session_interrupted
           << ",\n  \"imu_initialized\": " << counters_.imu_initialized
           << ",\n  \"terminal_fault\": " << counters_.terminal_fault
           << ",\n  \"accepted_lidar\": "
           << state.inputs.accepted_lidar_frames
           << ",\n  \"accepted_imu\": "
           << state.inputs.accepted_imu_samples
           << ",\n  \"evicted_lidar\": "
           << state.inputs.evicted_lidar_frames
           << ",\n  \"pool_exhausted_results\": "
           << state.outputs.pool_exhausted_frame_results
           << ",\n  \"published_nodes_high_water\": "
           << published_high_water
           << ",\n  \"live_nodes_high_water\": " << live_high_water
           << ",\n  \"live_nodes_limit\": " << live_limit
           << ",\n  \"rebuild_log_operations_high_water\": "
           << rebuild_log_high_water
           << ",\n  \"rebuild_log_operations_limit\": "
           << rebuild_log_limit
           << ",\n  \"total_processing_seconds\": "
           << total_processing_seconds << "\n}\n";
  }

  Options options_;
  OracleCounters counters_;
  std::vector<ResultRecord> results_;
  std::unique_ptr<fast_lio::core::FastLioCore> core_;
  rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr
      lidar_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscription_;
};

}  // namespace

// Runs until SIGINT, then emits evidence only after public-core shutdown.
int main(int argc, char** argv) {
  try {
    rclcpp::init(argc, argv);
    const Options options = parseOptions(rclcpp::remove_ros_arguments(
        argc, const_cast<const char* const*>(argv)));
    auto oracle = std::make_shared<CoreOracleNode>(options);
    oracle->writeReadyFile();
    rclcpp::spin(oracle);
    oracle->stopAndWrite();
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "phase6_mid360_core_oracle: " << error.what() << '\n';
    return 1;
  }
}
