#ifndef WAVEMAP_ROS_UTILS_POINTCLOUD_UNDISTORTION_H_
#define WAVEMAP_ROS_UTILS_POINTCLOUD_UNDISTORTION_H_

#include <optional>
#include <string>

#include <wavemap/core/data_structure/pointcloud.h>
#include <wavemap/core/utils/undistortion/stamped_pointcloud.h>

#include "wavemap_ros/utils/tf_transformer.h"

namespace wavemap {
/**
 * Compensate for the sensor's motion while it captured a point cloud.
 * @param pointcloud The point cloud, which must not be empty. Its points are
 *                   sorted by time.
 * @param fixed_frame Frame with respect to which the sensor's motion is
 *                    compensated.
 * @param num_intervals Number of equal time intervals that the cloud is divided
 *                      into. The sensor's pose is looked up at the start and
 *                      end of each interval, and interpolated in between.
 * @return An empty optional if one of the poses is not available (yet).
 */
std::optional<PosedPointcloud<>> undistortPointcloud(
    const TfTransformer& transformer,
    undistortion::StampedPointcloud& pointcloud, const std::string& fixed_frame,
    int num_intervals);
}  // namespace wavemap

#endif  // WAVEMAP_ROS_UTILS_POINTCLOUD_UNDISTORTION_H_
