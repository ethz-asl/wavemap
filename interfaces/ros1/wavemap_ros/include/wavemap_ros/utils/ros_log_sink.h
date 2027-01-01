#ifndef WAVEMAP_ROS_UTILS_ROS_LOG_SINK_H_
#define WAVEMAP_ROS_UTILS_ROS_LOG_SINK_H_

#include <string>

#include <wavemap/core/utils/logging.h>

namespace wavemap {
// Forwards messages from wavemap's C++ library to rosconsole
// NOTE: Enable it with logging::setSink(logToRosConsole).
void logToRosConsole(logging::Level level, const char* file, int line,
                     const std::string& message);
}  // namespace wavemap

#endif  // WAVEMAP_ROS_UTILS_ROS_LOG_SINK_H_
