#ifndef FAST_LIO_ROS2_OUTPUT_CHANNEL_LONG_RUN_TEST_SUPPORT_HPP
#define FAST_LIO_ROS2_OUTPUT_CHANNEL_LONG_RUN_TEST_SUPPORT_HPP

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>

#include <rclcpp/rclcpp.hpp>

#include "fast_lio/core/fast_lio_core.hpp"
#include "output_channel.hpp"

namespace fast_lio {
namespace ros2 {
namespace test {

inline constexpr std::uint64_t kWarmupResultCycles = 1000U;
inline constexpr std::uint64_t kMeasuredResultCycles = 10000U;
inline constexpr std::uint64_t kTotalResultCycles =
    kWarmupResultCycles + kMeasuredResultCycles;
inline constexpr std::size_t kSessionEventRounds = 2000U;
inline constexpr std::size_t kFreshNodeCycles = 32U;
inline constexpr auto kLongRunTimeout = std::chrono::minutes(5);

/**
 * Test-only drivers and observations for the output-channel long run.
 *
 * Tests call these helpers with public core/channel interfaces; for example,
 * drivePublicResults() advances a caller-owned timestamp index. The module
 * records process RSS only as context and must not infer bounds for the core,
 * map, PCL, DDS/RMW, files, or disk. Production code must not depend on it.
 */

// Reads current Linux resident bytes without assigning ownership to a module.
std::optional<std::uint64_t> readResidentBytes();

// Reads Linux peak RSS bytes for observational test output only.
std::optional<std::uint64_t> readPeakResidentBytes();

// Records one unsigned metric in the GTest XML without narrowing it.
void recordMetric(const char* name, std::uint64_t value);

// Drives public input until the real result callback reaches its target.
bool drivePublicResults(
    core::FastLioCore& core,
    const OutputChannel& channel,
    std::uint64_t target,
    std::size_t& input_index);

// Creates one context isolated from the process default.
rclcpp::Context::SharedPtr makeLongRunContext();

// Creates valid installed-style node options for the supplied context.
rclcpp::NodeOptions makeLongRunNodeOptions(
    const rclcpp::Context::SharedPtr& context);

}  // namespace test
}  // namespace ros2
}  // namespace fast_lio

#endif  // FAST_LIO_ROS2_OUTPUT_CHANNEL_LONG_RUN_TEST_SUPPORT_HPP
