#include "wavemap_ros/utils/ros_log_sink.h"

#include <filesystem>
#include <string>

#include <ros/console.h>

namespace wavemap {
void logToRosConsole(logging::Level level, const char* file, int line,
                     const std::string& message) {
  // NOTE: We include the location in the message because rosconsole would
  //       otherwise report the location of this function.
  const std::string text = std::filesystem::path(file).filename().string() +
                           ":" + std::to_string(line) + ": " + message;
  switch (level) {
    case logging::Level::kInfo:
      ROS_INFO_STREAM(text);
      break;
    case logging::Level::kWarning:
      ROS_WARN_STREAM(text);
      break;
    case logging::Level::kError:
      ROS_ERROR_STREAM(text);
      break;
    case logging::Level::kFatal:
      ROS_FATAL_STREAM(text);
      break;
  }
}
}  // namespace wavemap
