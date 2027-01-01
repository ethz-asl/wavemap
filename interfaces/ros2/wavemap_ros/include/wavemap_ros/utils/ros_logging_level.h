#ifndef WAVEMAP_ROS_UTILS_ROS_LOGGING_LEVEL_H_
#define WAVEMAP_ROS_UTILS_ROS_LOGGING_LEVEL_H_

#include <array>

#include <rclcpp/logger.hpp>
#include <wavemap/core/config/type_selector.h>

namespace wavemap {
struct RosLoggingLevel : public TypeSelector<RosLoggingLevel> {
  using TypeSelector<RosLoggingLevel>::TypeSelector;

  enum Id : TypeId { kDebug, kInfo, kWarning, kError, kFatal };

  static constexpr std::array names = {"debug", "info", "warning", "error",
                                       "fatal"};
  static constexpr std::array ros_levels = {
      rclcpp::Logger::Level::Debug, rclcpp::Logger::Level::Info,
      rclcpp::Logger::Level::Warn, rclcpp::Logger::Level::Error,
      rclcpp::Logger::Level::Fatal};

  void applyTo(rclcpp::Logger logger) const {
    logger.set_level(ros_levels[toTypeId()]);
  }
};
}  // namespace wavemap

#endif  // WAVEMAP_ROS_UTILS_ROS_LOGGING_LEVEL_H_
