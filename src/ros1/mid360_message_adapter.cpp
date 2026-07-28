#include "ros1/mid360_message_adapter.hpp"

#include <ros/console.h>

namespace fast_lio {
namespace ros1 {

bool convertMid360Message(
    const livox_ros_driver::CustomMsg& message,
    core::Mid360Frame& frame) {
  if (message.point_num != message.points.size()) {
    ROS_ERROR_STREAM(
        "Dropping Livox CustomMsg: point_num=" << message.point_num
        << " differs from points.size()=" << message.points.size());
    return false;
  }

  frame.timestamp_seconds = message.header.stamp.toSec();
  frame.points.clear();
  frame.points.reserve(message.points.size());
  for (const livox_ros_driver::CustomPoint& point : message.points) {
    frame.points.push_back(core::Mid360Point{
        point.x,
        point.y,
        point.z,
        point.reflectivity,
        point.tag,
        point.line,
        point.offset_time});
  }
  return true;
}

core::Mid360PreprocessorConfig makeMid360PreprocessorConfig(
    bool feature_enabled,
    int scan_lines,
    double blind,
    int point_filter_num) {
  return core::Mid360PreprocessorConfig{
      feature_enabled, scan_lines, blind, point_filter_num};
}

}  // namespace ros1
}  // namespace fast_lio
