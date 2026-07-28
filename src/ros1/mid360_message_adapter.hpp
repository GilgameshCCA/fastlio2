#ifndef FAST_LIO_ROS1_MID360_MESSAGE_ADAPTER_HPP
#define FAST_LIO_ROS1_MID360_MESSAGE_ADAPTER_HPP

#include <livox_ros_driver/CustomMsg.h>

#include "fast_lio/core/mid360_preprocessor.hpp"

namespace fast_lio {
namespace ros1 {

/**
 * ROS 1 boundary adapter for the Mid-360 core.
 *
 * Contract:
 * - Conversion preserves source point order and Livox field units:
 *   coordinates in metres, offset_time in nanoseconds, and timestamp in
 *   seconds.
 * - A point_num/points.size() mismatch is logged, returns false, and leaves
 *   frame unchanged. Success returns true and replaces frame.
 * - Configuration construction only transfers ROS parameter values; the core
 *   constructor owns validation and may throw std::invalid_argument.
 *
 * Example:
 *   core::Mid360Frame frame;
 *   if (convertMid360Message(message, frame)) {
 *     preprocessor.process(frame, cloud);
 *   }
 *
 * This module performs no filtering, feature extraction, buffering, or
 * timestamp synchronization. Core code must not depend on this ROS adapter.
 */

// Converts one complete Livox message; see the contract for failure behavior.
bool convertMid360Message(
    const livox_ros_driver::CustomMsg& message,
    core::Mid360Frame& frame);

// Packages ROS parameter values without validating or changing their units.
core::Mid360PreprocessorConfig makeMid360PreprocessorConfig(
    bool feature_enabled,
    int scan_lines,
    double blind,
    int point_filter_num);

}  // namespace ros1
}  // namespace fast_lio

#endif  // FAST_LIO_ROS1_MID360_MESSAGE_ADAPTER_HPP
