#include "node_test_support.hpp"

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>

#include <unistd.h>

#include "output_channel.hpp"

namespace fast_lio {
namespace ros2 {
namespace test {
namespace {

// Returns one ten-point plane frame that reaches the production mapping path.
core::Mid360Frame makeMappingFrame(double timestamp_seconds) {
  core::Mid360Frame frame;
  frame.timestamp_seconds = timestamp_seconds;
  frame.points.emplace_back();
  for (int x = -1; x <= 1; ++x) {
    for (int y = -1; y <= 1; ++y) {
      frame.points.push_back(core::Mid360Point{
          static_cast<float>(x),
          static_cast<float>(y),
          1.0F,
          static_cast<std::uint8_t>((x + 1) * 3 + y + 2),
          0x10,
          0,
          0});
    }
  }
  return frame;
}

// Returns one finite stationary native-unit IMU sample.
core::ImuSample makeMappingImu(double timestamp_seconds) {
  return core::ImuSample{
      timestamp_seconds,
      {0.0, 0.0, 1.0},
      {0.0, 0.0, 0.0}};
}

// Creates 80000 unique map voxels in one bounded spatial slab.
core::Mid360Frame makeCapacityFrame(
    const double timestamp_seconds,
    const std::size_t batch) {
  constexpr std::size_t kAxisPoints = 100U;
  constexpr std::size_t kLayerPoints =
      kAxisPoints * kAxisPoints;
  constexpr std::size_t kFramePoints = 80000U;
  core::Mid360Frame frame;
  frame.timestamp_seconds = timestamp_seconds;
  frame.points.reserve(kFramePoints);
  const float x_center =
      (static_cast<float>(batch) - 3.0F) * 80.0F;
  for (std::size_t index = 0U; index < kFramePoints; ++index) {
    const std::size_t x = index % kAxisPoints;
    const std::size_t y = (index / kAxisPoints) % kAxisPoints;
    const std::size_t z = index / kLayerPoints;
    frame.points.push_back(core::Mid360Point{
        x_center + (static_cast<float>(x) - 50.0F) * 0.6F,
        (static_cast<float>(y) - 50.0F) * 0.6F,
        2.0F + static_cast<float>(z) * 0.6F,
        static_cast<std::uint8_t>(index % 255U),
        0x10,
        static_cast<std::uint8_t>(index % 4U),
        0U});
  }
  return frame;
}

// Waits for one submitted capacity frame to produce output or terminate.
void waitForCapacityFrame(
    core::FastLioCore& core,
    const std::uint64_t prior_results) {
  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(60);
  while (true) {
    const core::CoreState state = core.state();
    if (state.lifecycle == core::CoreLifecycle::kTerminal ||
        state.outputs.delivered_frame_results > prior_results) {
      return;
    }
    if (std::chrono::steady_clock::now() >= deadline) {
      throw std::runtime_error("map-capacity frame processing timed out");
    }
    std::this_thread::yield();
  }
}

// Feeds enough real groups to prove the current session has passed its anchor.
void waitForMappedResult(core::FastLioCore& core) {
  const std::uint64_t prior_result_count =
      core.state().outputs.delivered_frame_results;
  for (std::size_t index = 0; index < 16U; ++index) {
    const double timestamp = static_cast<double>(index) * 0.01;
    if (core.pushLidar(makeMappingFrame(timestamp)).status !=
        core::InputStatus::kAccepted) {
      throw std::runtime_error("core mapping setup input was rejected");
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    if (core.pushImu(makeMappingImu(timestamp)).status !=
        core::InputStatus::kAccepted) {
      throw std::runtime_error("core mapping setup input was rejected");
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(10);
  while (core.state().outputs.delivered_frame_results <= prior_result_count) {
    if (std::chrono::steady_clock::now() >= deadline) {
      const auto state = core.state();
      throw std::runtime_error(
          "core mapping setup timed out: lidar=" +
          std::to_string(state.inputs.accepted_lidar_frames) +
          " imu=" + std::to_string(state.inputs.accepted_imu_samples) +
          " events=" +
          std::to_string(state.outputs.attempted_control_events) +
          " results=" +
          std::to_string(state.outputs.delivered_frame_results) +
          " lifecycle=" +
          std::to_string(static_cast<int>(state.lifecycle)));
    }
    std::this_thread::yield();
  }
}

// Waits until setup results stop advancing before the capacity workload.
void waitForResultQuiescence(core::FastLioCore& core) {
  auto stable_since = std::chrono::steady_clock::now();
  std::uint64_t observed =
      core.state().outputs.delivered_frame_results;
  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(10);
  while (std::chrono::steady_clock::now() < deadline) {
    const std::uint64_t current =
        core.state().outputs.delivered_frame_results;
    if (current != observed) {
      observed = current;
      stable_since = std::chrono::steady_clock::now();
    } else if (std::chrono::steady_clock::now() - stable_since >=
               std::chrono::milliseconds(250)) {
      return;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  throw std::runtime_error("core mapping setup did not become quiescent");
}

}  // namespace

// Creates one unique absolute directory below the system temporary root.
NodeTestRoot::NodeTestRoot() {
  static std::atomic<std::uint64_t> next_id{0};
  path_ = std::filesystem::temp_directory_path() /
      ("fast_lio_node_test_" + std::to_string(::getpid()) + "_" +
       std::to_string(next_id.fetch_add(1)));
  std::filesystem::create_directories(path_);
  path_ = std::filesystem::absolute(path_);
}

// Removes only the exact directory created by this object.
NodeTestRoot::~NodeTestRoot() {
  std::error_code error;
  std::filesystem::remove_all(path_, error);
}

// Returns the absolute output root used in parameter overrides.
const std::filesystem::path& NodeTestRoot::path() const noexcept {
  return path_;
}

// Creates and initializes one context isolated from the process default.
rclcpp::Context::SharedPtr makeNodeTestContext() {
  auto context = std::make_shared<rclcpp::Context>();
  int argc = 0;
  char** argv = nullptr;
  context->init(argc, argv);
  return context;
}

// Creates installed-YAML options plus bounded test output overrides.
rclcpp::NodeOptions makeNodeTestOptions(
    const rclcpp::Context::SharedPtr& context,
    const NodeTestRoot& root,
    std::vector<rclcpp::Parameter> extra_overrides) {
  rclcpp::NodeOptions options;
  options.context(context);
  options.arguments({
      "--ros-args", "--params-file", FAST_LIO_ROS2_TEST_CONFIG_PATH});
  std::vector<rclcpp::Parameter> overrides{
      rclcpp::Parameter("common/output_directory", root.path().string()),
      rclcpp::Parameter("pcd_save/pcd_save_en", false)};
  for (auto& parameter : extra_overrides) {
    overrides.push_back(std::move(parameter));
  }
  options.parameter_overrides(std::move(overrides));
  return options;
}

// Creates deterministic mapping options used by real-core fault process tests.
rclcpp::NodeOptions makeFaultNodeTestOptions(
    const rclcpp::Context::SharedPtr& context,
    const NodeTestRoot& root) {
  return makeNodeTestOptions(
      context,
      root,
      {
          rclcpp::Parameter("max_iteration", std::int64_t{4}),
          rclcpp::Parameter("filter_size_surf", 0.25),
          rclcpp::Parameter("mapping/det_range", 300.0),
          rclcpp::Parameter("mapping/fov_degree", 180.0),
          rclcpp::Parameter("preprocess/blind", 0.01),
          rclcpp::Parameter("point_filter_num", std::int64_t{1}),
          rclcpp::Parameter("mapping/extrinsic_est_en", true),
          rclcpp::Parameter(
              "mapping/extrinsic_T",
              std::vector<double>{0.0, 0.0, 0.0}),
          rclcpp::Parameter(
              "mapping/extrinsic_R",
              std::vector<double>{
                  1.0, 0.0, 0.0,
                  0.0, 1.0, 0.0,
                  0.0, 0.0, 1.0}),
      });
}

// Starts the real core and fills its adapter event FIFO before worker start.
core::StartResult startCoreWithEventOverflow(core::FastLioCore& core) {
  const core::StartResult started = core.start();
  if (started.status != core::StartStatus::kSuccess) {
    return started;
  }

  constexpr std::uint64_t kOverflowAttemptCount =
      OutputChannel::kEventCapacity + 1U;
  for (std::size_t transition_count = 0U;
       transition_count <= OutputChannel::kEventCapacity;
       ++transition_count) {
    waitForMappedResult(core);
    const auto mapped_state = core.state();
    if (mapped_state.outputs.attempted_control_events >=
        kOverflowAttemptCount) {
      return started;
    }
    const std::uint64_t current_session =
        mapped_state.session_id.value_or(0U);
    const auto transition = core.notifyInputDiscontinuity(
        core::InputDiscontinuityReason::kExternalInputLoss);
    if (transition.status != core::InputStatus::kAccepted) {
      throw std::runtime_error("core discontinuity was not accepted");
    }
    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (true) {
      const auto state = core.state();
      if (state.outputs.attempted_control_events >= kOverflowAttemptCount) {
        return started;
      }
      if (state.session_id.value_or(0U) > current_session) {
        break;
      }
      if (std::chrono::steady_clock::now() >= deadline) {
        const auto timed_out = core.state();
        throw std::runtime_error(
            "core session transition setup timed out: prior_session=" +
            std::to_string(current_session) +
            " current_session=" +
            std::to_string(timed_out.session_id.value_or(0U)) +
            " events=" +
            std::to_string(timed_out.outputs.attempted_control_events));
      }
      std::this_thread::yield();
    }
  }
  throw std::runtime_error("core event overflow setup did not fill FIFO");
}

// Starts the core and reaches its real 500000-node limit through public input.
core::StartResult startCoreWithMapCapacityFault(core::FastLioCore& core) {
  const core::StartResult started = core.start();
  if (started.status != core::StartStatus::kSuccess) {
    return started;
  }
  waitForMappedResult(core);
  if (core.pushImu(makeMappingImu(0.16)).status !=
      core::InputStatus::kAccepted) {
    throw std::runtime_error("core mapping setup tail IMU was rejected");
  }
  waitForResultQuiescence(core);
  for (std::size_t batch = 0U; batch < 8U; ++batch) {
    const core::CoreState before = core.state();
    if (before.lifecycle == core::CoreLifecycle::kTerminal) {
      break;
    }
    const double timestamp = 0.17 + static_cast<double>(batch) * 0.02;
    if (core.pushLidar(makeCapacityFrame(timestamp, batch)).status !=
        core::InputStatus::kAccepted ||
        core.pushImu(makeMappingImu(timestamp + 0.01)).status !=
        core::InputStatus::kAccepted) {
      throw std::runtime_error("map-capacity public input was rejected early");
    }
    waitForCapacityFrame(
        core, before.outputs.delivered_frame_results);
  }
  const core::CoreState faulted = core.state();
  if (faulted.lifecycle != core::CoreLifecycle::kTerminal ||
      faulted.terminal_fault != core::TerminalFaultReason::kMapCapacity) {
    throw std::runtime_error(
        "public map workload did not reach kMapCapacity: lifecycle=" +
        std::to_string(static_cast<int>(faulted.lifecycle)) +
        " reason=" +
        std::to_string(faulted.terminal_fault.has_value()
            ? static_cast<int>(*faulted.terminal_fault)
            : -1) +
        " published=" +
        std::to_string(faulted.map_memory.published_nodes) +
        " results=" +
        std::to_string(faulted.outputs.delivered_frame_results));
  }
  return started;
}

}  // namespace test
}  // namespace ros2
}  // namespace fast_lio
