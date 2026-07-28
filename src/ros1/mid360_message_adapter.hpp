#ifndef FAST_LIO_ROS1_MID360_MESSAGE_ADAPTER_HPP
#define FAST_LIO_ROS1_MID360_MESSAGE_ADAPTER_HPP

#include <livox_ros_driver/CustomMsg.h>

#include "fast_lio/core/mid360_preprocessor.hpp"

namespace fast_lio {
namespace ros1 {

bool convertMid360Message(
    const livox_ros_driver::CustomMsg& message,
    core::Mid360Frame& frame);

core::Mid360PreprocessorConfig makeMid360PreprocessorConfig(
    bool feature_enabled,
    int scan_lines,
    double blind,
    int point_filter_num);

}  // namespace ros1
}  // namespace fast_lio

#endif  // FAST_LIO_ROS1_MID360_MESSAGE_ADAPTER_HPP
