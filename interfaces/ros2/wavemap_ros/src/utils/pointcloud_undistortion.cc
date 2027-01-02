#include "wavemap_ros/utils/pointcloud_undistortion.h"

#include <optional>
#include <string>

#include <wavemap/core/utils/profile/profiler_interface.h>
#include <wavemap/core/utils/undistortion/pointcloud_undistortion.h>

namespace wavemap {
std::optional<PosedPointcloud<>> undistortPointcloud(
    const TfTransformer& transformer,
    undistortion::StampedPointcloud& pointcloud, const std::string& fixed_frame,
    int num_intervals) {
  ProfilerZoneScoped;
  using undistortion::TimeAbsolute;
  const std::string& sensor_frame = pointcloud.getSensorFrame();

  // NOTE: The interval is rounded up to make sure that the last pose never
  //       precedes the last point, and that the interval is never zero.
  const TimeAbsolute start_time = pointcloud.getStartTime();
  const TimeAbsolute interval =
      (pointcloud.getEndTime() - start_time) / num_intervals + 1;

  // Return early if the last pose is not available yet, which is the most
  // common reason why clouds can't be undistorted
  if (!transformer.lookupTransform(fixed_frame, sensor_frame,
                                   start_time + num_intervals * interval)) {
    return std::nullopt;
  }

  undistortion::StampedPoseBuffer pose_buffer;
  pose_buffer.reserve(num_intervals + 1);
  for (int idx = 0; idx <= num_intervals; ++idx) {
    const TimeAbsolute stamp = start_time + idx * interval;
    const auto T_W_C =
        transformer.lookupTransform(fixed_frame, sensor_frame, stamp);
    if (!T_W_C) {
      return std::nullopt;
    }
    pose_buffer.emplace_back(stamp, *T_W_C);
  }
  return undistortion::compensate_motion(pose_buffer, pointcloud);
}
}  // namespace wavemap
