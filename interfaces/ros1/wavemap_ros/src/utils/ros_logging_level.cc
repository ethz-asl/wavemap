#include "wavemap_ros/utils/ros_logging_level.h"

#include <algorithm>
#include <string>

namespace wavemap {
RosLoggingLevel::operator logging::Level() const {
  // NOTE: Wavemap's C++ library has no debug level.
  return static_cast<logging::Level>(std::max(id_ - 1, 0));
}

bool RosLoggingLevel::applyToRosConsole(const std::string& name) const {
  if (ros::console::set_logger_level(name, ros_levels[toTypeId()])) {
    ros::console::notifyLoggerLevelsChanged();
    return true;
  }
  return false;
}
}  // namespace wavemap
