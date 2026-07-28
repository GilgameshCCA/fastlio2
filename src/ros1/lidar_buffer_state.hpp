#ifndef FAST_LIO_ROS1_LIDAR_BUFFER_STATE_HPP
#define FAST_LIO_ROS1_LIDAR_BUFFER_STATE_HPP

namespace fast_lio {
namespace ros1 {

/**
 * Atomically consistent LiDAR queue-reset operation for the ROS callback.
 *
 * Contract:
 * - Clears the paired point-cloud and timestamp containers and resets the
 *   pending-message flag.
 * - The caller must hold the mutex protecting all three objects for the whole
 *   call; this function deliberately performs no locking.
 * - Both buffer types must provide clear().
 *
 * Example:
 *   std::lock_guard<std::mutex> lock(buffer_mutex);
 *   resetLidarBufferState(lidar_buffer, time_buffer, lidar_pushed);
 *
 * This helper does not detect timestamp rollback, choose synchronization
 * policy, or accept buffers protected by different locks.
 */

// Restores paired LiDAR buffers and their pending flag to the empty state.
template <typename LidarBuffer, typename TimeBuffer>
void resetLidarBufferState(
    LidarBuffer& lidar_buffer,
    TimeBuffer& time_buffer,
    bool& lidar_pushed) {
  lidar_buffer.clear();
  time_buffer.clear();
  lidar_pushed = false;
}

}  // namespace ros1
}  // namespace fast_lio

#endif  // FAST_LIO_ROS1_LIDAR_BUFFER_STATE_HPP
