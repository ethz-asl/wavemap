#ifndef WAVEMAP_ROS_CONVERSIONS_SENSOR_MSG_CONVERSIONS_H_
#define WAVEMAP_ROS_CONVERSIONS_SENSOR_MSG_CONVERSIONS_H_

#include <optional>
#include <string>

#include <builtin_interfaces/msg/time.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <wavemap/core/data_structure/image.h>
#include <wavemap/core/data_structure/pointcloud.h>
#include <wavemap/core/utils/undistortion/stamped_pointcloud.h>

namespace wavemap::convert {
/**
 * Convert a depth image to wavemap's convention, which indexes images by (x, y)
 * instead of (row, column).
 * @param depth_scale_factor Factor that converts the image's values to meters.
 * @return An empty optional if the image's encoding is not 32FC1, 16UC1 or
 *         mono16, or if the message is malformed.
 * @note Pixels that aren't finite are set to zero, such that the integrators
 *       treat them as unobserved.
 */
std::optional<Image<>> rosMsgToDepthImage(const sensor_msgs::msg::Image& msg,
                                          FloatingPoint depth_scale_factor);

/**
 * Convert a point cloud whose x, y and z fields are of type float32.
 * @param time_field_name Name of the uint32 field that holds the time offset of
 *                        each point with respect to the message's header.stamp,
 *                        in nanoseconds. If left empty, all offsets are zero.
 * @return An empty optional if a field is missing or has a different type, or
 *         if the message is malformed.
 */
std::optional<undistortion::StampedPointcloud> rosMsgToStampedPointcloud(
    const sensor_msgs::msg::PointCloud2& msg,
    const std::string& time_field_name = "");

sensor_msgs::msg::PointCloud2 pointcloudToRosMsg(
    const Pointcloud<>& pointcloud, const std::string& frame_id,
    const builtin_interfaces::msg::Time& stamp);
}  // namespace wavemap::convert

#endif  // WAVEMAP_ROS_CONVERSIONS_SENSOR_MSG_CONVERSIONS_H_
