#ifndef FAST_LIO_ROS2_MID360_MESSAGE_ADAPTER_HPP
#define FAST_LIO_ROS2_MID360_MESSAGE_ADAPTER_HPP

#include <livox_ros_driver2/msg/custom_msg.hpp>

#include "fast_lio/core/sensor_data.hpp"
#include "input_adapter_status.hpp"

namespace fast_lio {
namespace ros2 {

/**
 * Pure Driver2 CustomMsg to ROS-free Mid-360 value conversion.
 *
 * Contract:
 * - Conversion preserves the source timestamp, point order, coordinates,
 *   reflectivity, tag, line, and nanosecond offset without scaling or rotation.
 * - The status is one of the four frozen LiDAR outcomes. Any rejection leaves
 *   the caller-provided frame unchanged; allocation failure also occurs before
 *   the final no-throw move commit.
 *
 * Example:
 *   core::Mid360Frame frame;
 *   if (convertMid360Message(message, frame) ==
 *       Mid360ConversionStatus::kAccepted) {
 *     core.pushLidar(std::move(frame));
 *   }
 *
 * This module is stateless and performs no filtering, synchronization, core
 * call, diagnostics update, logging, I/O, waiting, or recovery. Callers must
 * not use it as a shared-state boundary or retain references to message data.
 */

// Converts one complete Driver2 message and commits only on success.
Mid360ConversionStatus convertMid360Message(
    const livox_ros_driver2::msg::CustomMsg& message,
    core::Mid360Frame& frame);

}  // namespace ros2
}  // namespace fast_lio

#endif  // FAST_LIO_ROS2_MID360_MESSAGE_ADAPTER_HPP
