#include "wavemap_ros/utils/ros_logging_level.h"

#include <string>

namespace wavemap {
bool RosLoggingLevel::applyToRosConsole(const std::string& name) const {
  if (ros::console::set_logger_level(name, ros_levels[toTypeId()])) {
    ros::console::notifyLoggerLevelsChanged();
    return true;
  }
  return false;
}
}  // namespace wavemap
