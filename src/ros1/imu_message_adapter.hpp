#ifndef FAST_LIO_ROS1_IMU_MESSAGE_ADAPTER_HPP
#define FAST_LIO_ROS1_IMU_MESSAGE_ADAPTER_HPP

#include <sensor_msgs/Imu.h>

#include "fast_lio/core/sensor_data.hpp"

namespace fast_lio {
namespace ros1 {

/**
 * ROS 1 boundary adapter for one IMU value.
 *
 * Public interface:
 * - convertImuMessage() copies the source timestamp, linear acceleration, and
 *   angular velocity into one ROS-independent core value.
 *
 * Values retain seconds, Mid-360 native specific force `g`, `rad/s`, and
 * source IMU axes; no scaling or unit inference occurs. A non-finite copied
 * field returns false and leaves the target unchanged. Orientation,
 * covariance, frame id, buffering, clock correction, synchronization,
 * preprocessing, processor math, and epoch coordination are outside this
 * module. Core code must not depend on this ROS adapter.
 *
 * Example:
 *   core::ImuSample sample;
 *   if (convertImuMessage(message, sample)) {
 *     frontend.pushImu(sample);
 *   }
 */

// Converts one finite ROS IMU message without modifying the target on failure.
bool convertImuMessage(
    const sensor_msgs::Imu& message,
    core::ImuSample& sample);

}  // namespace ros1
}  // namespace fast_lio

#endif  // FAST_LIO_ROS1_IMU_MESSAGE_ADAPTER_HPP
