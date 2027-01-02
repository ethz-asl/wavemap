#include <cstdlib>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <wavemap/core/utils/logging.h>
#include <wavemap/core/utils/profile/resource_monitor.h>
#include <wavemap_ros_conversions/config_conversions.h>

#include "wavemap_ros/ros_server.h"
#include "wavemap_ros/utils/bag_processing.h"
#include "wavemap_ros/utils/ros_log_sink.h"

int main(int argc, char** argv) {
  const auto args = rclcpp::init_and_remove_ros_arguments(argc, argv);
  wavemap::logging::setSink(wavemap::logToRos);

  const auto node = std::make_shared<rclcpp::Node>("wavemap");
  if (args.size() < 4) {
    RCLCPP_ERROR(node->get_logger(),
                 "Usage: ros2 run wavemap_ros bag_processor CONFIG_FILE "
                 "OUTPUT_MAP BAG [BAG ...]");
    return EXIT_FAILURE;
  }
  const std::string& config_file = args[1];
  const std::filesystem::path output_map = args[2];
  const std::vector<std::string> bag_paths(args.begin() + 3, args.end());

  // Check the output path now, instead of failing after processing the bags
  if (std::filesystem::is_directory(output_map) ||
      !std::filesystem::is_directory(
          std::filesystem::absolute(output_map).parent_path())) {
    RCLCPP_ERROR_STREAM(node->get_logger(), "Can't save the map to "
                                                << output_map
                                                << ". Please specify a file "
                                                   "in an existing directory.");
    return EXIT_FAILURE;
  }

  const auto params = wavemap::convert::yamlFileToParams(config_file);
  if (!params) {
    return EXIT_FAILURE;
  }
  const auto server =
      wavemap::RosServer::create(node, *params, /*listen_to_tf=*/false);
  if (!server) {
    RCLCPP_ERROR_STREAM(node->get_logger(), "Config file \""
                                                << config_file
                                                << "\" is invalid. Exiting.");
    return EXIT_FAILURE;
  }

  wavemap::ResourceMonitor resource_monitor;
  resource_monitor.start();
  if (!wavemap::processBags(bag_paths, *node, *server)) {
    return EXIT_FAILURE;
  }
  resource_monitor.stop();
  if (!server->saveMap(output_map)) {
    return EXIT_FAILURE;
  }
  RCLCPP_INFO_STREAM(node->get_logger(),
                     "Saved map to "
                         << output_map << ".\nResource usage:\n"
                         << resource_monitor.getLastEpisodeResourceUsageStats()
                         << "\n* Map size: "
                         << server->getMap()->getMemoryUsage() / 1024 << " kB");

  rclcpp::shutdown();
  return EXIT_SUCCESS;
}
