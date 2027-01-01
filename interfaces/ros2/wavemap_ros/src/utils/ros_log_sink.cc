#include "wavemap_ros/utils/ros_log_sink.h"

#include <filesystem>
#include <string>

#include <rclcpp/logging.hpp>

namespace wavemap {
void logToRos(logging::Level level, const char* file, int line,
              const std::string& message) {
  // NOTE: We include the location in the message because rclcpp would otherwise
  //       report the location of this function.
  const std::string text = std::filesystem::path(file).filename().string() +
                           ":" + std::to_string(line) + ": " + message;
  const auto logger = rclcpp::get_logger(kLibraryLoggerName);
  switch (level) {
    case logging::Level::kInfo:
      RCLCPP_INFO_STREAM(logger, text);
      break;
    case logging::Level::kWarning:
      RCLCPP_WARN_STREAM(logger, text);
      break;
    case logging::Level::kError:
      RCLCPP_ERROR_STREAM(logger, text);
      break;
    case logging::Level::kFatal:
      RCLCPP_FATAL_STREAM(logger, text);
      break;
  }
}
}  // namespace wavemap
