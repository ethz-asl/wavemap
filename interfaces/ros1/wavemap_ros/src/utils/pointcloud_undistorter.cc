#include "wavemap_ros/utils/pointcloud_undistorter.h"

#include <string>

#include <wavemap/core/utils/profile/profiler_interface.h>
#include <wavemap/core/utils/undistortion/pointcloud_undistortion.h>
#include <wavemap_ros_conversions/time_conversions.h>

namespace wavemap {
PointcloudUndistorter::Result PointcloudUndistorter::undistortPointcloud(
    undistortion::StampedPointcloud& stamped_pointcloud,
    PosedPointcloud<>& undistorted_pointcloud, const std::string& fixed_frame) {
  ProfilerZoneScoped;
  using undistortion::TimeAbsolute;

  // Divide the time interval spanned by the pointcloud into equal steps
  // NOTE: The step size is rounded up to make sure that the last pose never
  //       precedes the last point, and that the step size is never zero.
  const TimeAbsolute start_time = stamped_pointcloud.getStartTime();
  const TimeAbsolute end_time = stamped_pointcloud.getEndTime();
  const TimeAbsolute step_size =
      (end_time - start_time) / num_interpolation_intervals_per_cloud_ + 1;
  const int num_time_steps = num_interpolation_intervals_per_cloud_ + 1;
  const TimeAbsolute last_pose_time =
      start_time + num_interpolation_intervals_per_cloud_ * step_size;

  // Make sure all transforms are available
  // NOTE: We check the end time first, because pointclouds that are newer than
  //       the latest transform can still be processed later on.
  if (!transformer_->isTransformAvailable(
          fixed_frame, stamped_pointcloud.getSensorFrame(),
          convert::nanoSecondsToRosTime(last_pose_time))) {
    return Result::kEndTimeNotInTfBuffer;
  }
  if (!transformer_->isTransformAvailable(
          fixed_frame, stamped_pointcloud.getSensorFrame(),
          convert::nanoSecondsToRosTime(start_time))) {
    return Result::kStartTimeNotInTfBuffer;
  }

  // Buffer the transforms
  undistortion::StampedPoseBuffer pose_buffer;
  pose_buffer.reserve(num_time_steps);
  for (int step_idx = 0; step_idx < num_time_steps; ++step_idx) {
    const auto stamp = start_time + step_idx * step_size;
    const auto pose = transformer_->lookupTransform(
        fixed_frame, stamped_pointcloud.getSensorFrame(),
        convert::nanoSecondsToRosTime(stamp));
    if (pose) {
      pose_buffer.emplace_back(stamp, *pose);
    } else {
      ROS_WARN_STREAM("Failed to buffer intermediate pose at time "
                      << convert::nanoSecondsToRosTime(stamp) << ".");
      return Result::kIntermediateTimeNotInTfBuffer;
    }
  }

  // Apply motion undistortion and return the result
  undistorted_pointcloud =
      undistortion::compensate_motion(pose_buffer, stamped_pointcloud);
  return Result::kSuccess;
}
}  // namespace wavemap
