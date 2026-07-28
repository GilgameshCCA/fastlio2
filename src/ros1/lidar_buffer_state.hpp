#ifndef FAST_LIO_ROS1_LIDAR_BUFFER_STATE_HPP
#define FAST_LIO_ROS1_LIDAR_BUFFER_STATE_HPP

namespace fast_lio {
namespace ros1 {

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
