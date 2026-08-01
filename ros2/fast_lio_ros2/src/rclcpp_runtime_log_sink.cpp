#include "rclcpp_runtime_log_sink.hpp"

#include <rclcpp/logging.hpp>

namespace fast_lio {
namespace ros2 {
namespace {

// Returns one stable subject label for the closed structured enum.
const char* subjectToken(RuntimeLogSubject subject) noexcept {
  switch (subject) {
    case RuntimeLogSubject::kNone:
      return "none";
    case RuntimeLogSubject::kLidar:
      return "lidar";
    case RuntimeLogSubject::kImu:
      return "imu";
    case RuntimeLogSubject::kDiscontinuity:
      return "discontinuity";
  }
  return "none";
}

}  // namespace

// Copies the node logger handle used by all later serial emissions.
RclcppRuntimeLogSink::RclcppRuntimeLogSink(rclcpp::Logger logger) noexcept
    : logger_(std::move(logger)) {}

// Renders one bounded record at its manifest-defined severity.
bool RclcppRuntimeLogSink::emit(const RuntimeLogRecord& record) noexcept {
  const char* format =
      "reason=%s subject=%s values=[%llu,%llu,%llu,%llu,%llu,%llu] "
      "metrics=[%.9g,%.9g,%.9g,%.9g,%.9g,%.9g]";
#define FAST_LIO_LOG_ARGUMENTS                                               \
  record.descriptor.token, subjectToken(record.subject),                    \
      static_cast<unsigned long long>(record.values[0]),                    \
      static_cast<unsigned long long>(record.values[1]),                    \
      static_cast<unsigned long long>(record.values[2]),                    \
      static_cast<unsigned long long>(record.values[3]),                    \
      static_cast<unsigned long long>(record.values[4]),                    \
      static_cast<unsigned long long>(record.values[5]),                    \
      record.metrics[0], record.metrics[1], record.metrics[2],              \
      record.metrics[3], record.metrics[4], record.metrics[5]
  try {
    switch (record.descriptor.level) {
      case RuntimeLogLevel::kDebug:
        RCLCPP_DEBUG(
            logger_, format, FAST_LIO_LOG_ARGUMENTS);
        return true;
      case RuntimeLogLevel::kInfo:
        RCLCPP_INFO(
            logger_, format, FAST_LIO_LOG_ARGUMENTS);
        return true;
      case RuntimeLogLevel::kWarn:
        RCLCPP_WARN(
            logger_, format, FAST_LIO_LOG_ARGUMENTS);
        return true;
      case RuntimeLogLevel::kError:
        RCLCPP_ERROR(
            logger_, format, FAST_LIO_LOG_ARGUMENTS);
        return true;
      case RuntimeLogLevel::kFatal:
        RCLCPP_FATAL(
            logger_, format, FAST_LIO_LOG_ARGUMENTS);
        return true;
    }
  } catch (...) {
    return false;
  }
#undef FAST_LIO_LOG_ARGUMENTS
  return false;
}

}  // namespace ros2
}  // namespace fast_lio
