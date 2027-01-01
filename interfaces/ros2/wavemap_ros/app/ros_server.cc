#include "wavemap_ros/ros_server.h"

#include <cstdlib>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <wavemap/core/utils/logging.h>
#include <wavemap_ros_conversions/config_conversions.h>

#include "wavemap_ros/utils/ros_log_sink.h"

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  wavemap::logging::setSink(wavemap::logToRos);

  const auto node = std::make_shared<rclcpp::Node>("wavemap");
  const auto config_file = node->declare_parameter("config_file", "");
  if (config_file.empty()) {
    RCLCPP_ERROR(node->get_logger(),
                 "Please set ROS parameter \"config_file\" to the path of a "
                 "wavemap config.");
    return EXIT_FAILURE;
  }
  const auto params = wavemap::convert::yamlFileToParams(config_file);
  if (!params) {
    return EXIT_FAILURE;
  }
  const auto server = wavemap::RosServer::create(node, *params);
  if (!server) {
    RCLCPP_ERROR_STREAM(node->get_logger(), "Config file \""
                                                << config_file
                                                << "\" is invalid. Exiting.");
    return EXIT_FAILURE;
  }

  rclcpp::spin(node);
  rclcpp::shutdown();
  return EXIT_SUCCESS;
}
