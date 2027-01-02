#ifndef WAVEMAP_ROS_UTILS_BAG_PROCESSING_H_
#define WAVEMAP_ROS_UTILS_BAG_PROCESSING_H_

#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "wavemap_ros/ros_server.h"

namespace wavemap {
/**
 * Integrate the measurements from one or more bags into a server's map, as fast
 * as possible. Messages are passed to the server's inputs directly, without
 * sending them over ROS. Processing the same bags again therefore always yields
 * the same map.
 * @param bag_paths The bags to process. Their messages are merged based on the
 *                  time at which they were recorded.
 * @param node The server's node.
 * @param server The server, which must not listen to TF. Transforms are read
 *               from the bags instead.
 * @return False if a bag could not be read, does not contain the topics of the
 *         server's inputs, or none of its measurements could be integrated.
 * @note Calls setMapTime with the time of each message. The time stays set
 *       afterward, since the server's map operations have last run at that
 * time.
 */
bool processBags(const std::vector<std::string>& bag_paths, rclcpp::Node& node,
                 RosServer& server);
}  // namespace wavemap

#endif  // WAVEMAP_ROS_UTILS_BAG_PROCESSING_H_
