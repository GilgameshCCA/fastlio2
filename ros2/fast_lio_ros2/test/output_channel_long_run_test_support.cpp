#include "output_channel_long_run_test_support.hpp"

#include <gtest/gtest.h>

#include <fstream>
#include <memory>
#include <string>
#include <thread>

#include <sys/resource.h>
#include <unistd.h>

namespace fast_lio {
namespace ros2 {
namespace test {
namespace {

// Returns one fixed plane frame that reaches the public mapping callback.
core::Mid360Frame makeFrame(double timestamp_seconds) {
  core::Mid360Frame frame;
  frame.timestamp_seconds = timestamp_seconds;
  frame.points.push_back({});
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

// Returns one finite native-unit public IMU sample.
core::ImuSample makeImu(double timestamp_seconds) {
  return {
      timestamp_seconds,
      {0.0, 0.0, 1.0},
      {0.0, 0.0, 0.0}};
}

}  // namespace

// Reads current Linux resident bytes without assigning ownership to a module.
std::optional<std::uint64_t> readResidentBytes() {
  std::ifstream statm("/proc/self/statm");
  std::uint64_t total_pages = 0;
  std::uint64_t resident_pages = 0;
  if (!(statm >> total_pages >> resident_pages)) {
    return std::nullopt;
  }
  const long page_size = sysconf(_SC_PAGESIZE);
  if (page_size <= 0) {
    return std::nullopt;
  }
  return resident_pages * static_cast<std::uint64_t>(page_size);
}

// Reads Linux peak RSS bytes for observational test output only.
std::optional<std::uint64_t> readPeakResidentBytes() {
  rusage usage{};
  if (getrusage(RUSAGE_SELF, &usage) != 0 || usage.ru_maxrss < 0) {
    return std::nullopt;
  }
  return static_cast<std::uint64_t>(usage.ru_maxrss) * 1024U;
}

// Records one unsigned metric in the GTest XML without narrowing it.
void recordMetric(const char* name, std::uint64_t value) {
  testing::Test::RecordProperty(name, std::to_string(value));
}

// Drives public input until the real result callback reaches its target.
bool drivePublicResults(
    core::FastLioCore& core,
    const OutputChannel& channel,
    std::uint64_t target,
    std::size_t& input_index) {
  const auto deadline = std::chrono::steady_clock::now() + kLongRunTimeout;
  while (channel.resultSnapshot().accepted_count < target) {
    if (std::chrono::steady_clock::now() >= deadline) {
      return false;
    }
    const std::uint64_t before = channel.resultSnapshot().accepted_count;
    const std::size_t group_count = input_index == 0U ? 16U : 1U;
    for (std::size_t group = 0; group < group_count; ++group) {
      const double timestamp = static_cast<double>(input_index) * 0.01;
      ++input_index;
      if (core.pushLidar(makeFrame(timestamp)).status !=
              core::InputStatus::kAccepted ||
          core.pushImu(makeImu(timestamp)).status !=
              core::InputStatus::kAccepted) {
        return false;
      }
    }
    while (channel.resultSnapshot().accepted_count == before &&
           std::chrono::steady_clock::now() < deadline) {
      std::this_thread::yield();
    }
  }
  return channel.resultSnapshot().accepted_count == target;
}

// Creates one context isolated from the process default.
rclcpp::Context::SharedPtr makeLongRunContext() {
  auto context = std::make_shared<rclcpp::Context>();
  int argc = 0;
  char** argv = nullptr;
  context->init(argc, argv);
  return context;
}

// Creates valid installed-style node options for the supplied context.
rclcpp::NodeOptions makeLongRunNodeOptions(
    const rclcpp::Context::SharedPtr& context) {
  rclcpp::NodeOptions options;
  options.context(context);
  options.arguments({
      "--ros-args", "--params-file", FAST_LIO_ROS2_TEST_CONFIG_PATH});
  return options;
}

}  // namespace test
}  // namespace ros2
}  // namespace fast_lio
