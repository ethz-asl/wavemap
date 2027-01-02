#ifndef WAVEMAP_ROS_UTILS_ROS_LOG_SINK_H_
#define WAVEMAP_ROS_UTILS_ROS_LOG_SINK_H_

#include <string>

#include <wavemap/core/utils/logging.h>

namespace wavemap {
//! Name of the ROS logger that receives the messages of wavemap's C++ library.
constexpr auto kLibraryLoggerName = "wavemap";

//! Forwards messages from wavemap's C++ library to ROS. Enable it with
//! logging::setSink(logToRos).
void logToRos(logging::Level level, const char* file, int line,
              const std::string& message);
}  // namespace wavemap

#endif  // WAVEMAP_ROS_UTILS_ROS_LOG_SINK_H_
