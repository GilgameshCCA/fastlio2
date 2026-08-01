#ifndef FAST_LIO_ROS2_IMU_MESSAGE_ADAPTER_HPP
#define FAST_LIO_ROS2_IMU_MESSAGE_ADAPTER_HPP

#include <sensor_msgs/msg/imu.hpp>

#include "fast_lio/core/sensor_data.hpp"
#include "input_adapter_status.hpp"

namespace fast_lio {
namespace ros2 {

/**
 * Pure sensor_msgs IMU to ROS-free native Mid-360 value conversion.
 *
 * Contract:
 * - Conversion copies the source timestamp, linear acceleration as native
 *   specific force in g, and angular velocity in rad/s without scaling,
 *   rotation, synchronization, or covariance interpretation.
 * - Orientation and all covariance fields are ignored. A rejected message
 *   returns one closed status and leaves the caller-provided sample unchanged.
 *
 * Example:
 *   core::ImuSample sample;
 *   if (convertImuMessage(message, sample) == ImuConversionStatus::kAccepted) {
 *     core.pushImu(sample);
 *   }
 *
 * This stateless module does not call the core, access output diagnostics,
 * log, perform I/O, wait, retry, or retain references to the ROS message.
 */

// Converts one IMU message and commits the core value only on success.
ImuConversionStatus convertImuMessage(
    const sensor_msgs::msg::Imu& message,
    core::ImuSample& sample);

}  // namespace ros2
}  // namespace fast_lio

#endif  // FAST_LIO_ROS2_IMU_MESSAGE_ADAPTER_HPP
