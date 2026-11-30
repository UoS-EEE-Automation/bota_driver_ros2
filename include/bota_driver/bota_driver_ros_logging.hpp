#ifndef BOTA_DRIVER_ROS_LOGGING_HPP
#define BOTA_DRIVER_ROS_LOGGING_HPP

#include <string_view>

#include <rcutils/error_handling.h>
#include <rcutils/logging.h>
#include <rclcpp/logger.hpp>
#include <rclcpp/logging.hpp>

#include "bota_driver_logging.hpp"

namespace bota_driver
{

// The driver already filters its messages by "log_level" in the JSON config, so
// everything it delivers to the callback was asked for. ROS loggers default to
// INFO, which would drop the driver's DEBUG/TRACE messages a second time.
// This lowers the logger to DEBUG so the JSON is the only switch, unless a level
// was set explicitly (e.g. --ros-args --log-level <name>:=warn), which still wins.
// Side effect: RCLCPP_DEBUG calls of your own on this logger become visible too.
// Call it before constructing the driver.
inline void let_driver_messages_through(const rclcpp::Logger & logger)
{
  if (rcutils_logging_get_logger_level(logger.get_name()) == RCUTILS_LOG_SEVERITY_UNSET)
  {
    if (rcutils_logging_set_logger_level(logger.get_name(), RCUTILS_LOG_SEVERITY_DEBUG) !=
        RCUTILS_RET_OK)
    {
      RCLCPP_WARN(logger,
                  "Could not lower the log level to DEBUG (%s): BotaDriver DEBUG/TRACE "
                  "messages need --ros-args --log-level %s:=debug",
                  rcutils_get_error_string().str, logger.get_name());
      rcutils_reset_error();
    }
  }
}

// Routes BotaDriver log messages into an rclcpp logger, formatted as
//   [<logger name>]: [<driver prefix>] <message>
// e.g. [bota_driver_node]: [bota_ft:left_wrist] Connected to sensor
//
// The logger is captured by value (no `this`), so the callback stays valid even
// while the owning node / hardware interface is being destroyed. rclcpp logging
// is thread-safe, so the driver's internal threads can call this concurrently.
inline bota::LogCallback make_ros_log_callback(rclcpp::Logger logger)
{
  return [logger](bota::LogLevel level, std::string_view prefix, std::string_view msg) {
    // prefix and msg are string_views, not null-terminated
    const int plen = static_cast<int>(prefix.size());
    const int mlen = static_cast<int>(msg.size());
    switch (level)
    {
      case bota::LogLevel::Trace:  // ROS 2 has no TRACE level
      case bota::LogLevel::Debug:
        RCLCPP_DEBUG(logger, "[%.*s] %.*s", plen, prefix.data(), mlen, msg.data());
        break;
      case bota::LogLevel::Info:
        RCLCPP_INFO(logger, "[%.*s] %.*s", plen, prefix.data(), mlen, msg.data());
        break;
      case bota::LogLevel::Warn:
        RCLCPP_WARN(logger, "[%.*s] %.*s", plen, prefix.data(), mlen, msg.data());
        break;
      case bota::LogLevel::Error:
        RCLCPP_ERROR(logger, "[%.*s] %.*s", plen, prefix.data(), mlen, msg.data());
        break;
      case bota::LogLevel::Off:  // threshold only, never delivered by the driver
        break;
    }
  };
}

}  // namespace bota_driver

#endif  // BOTA_DRIVER_ROS_LOGGING_HPP