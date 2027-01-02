#include "wavemap_ros/inputs/ros_input_base.h"

#include <algorithm>
#include <memory>
#include <string>
#include <utility>

#include <wavemap_ros_conversions/time_conversions.h>

namespace wavemap {
RosInputBase::RosInputBase(rclcpp::Node::SharedPtr node,
                           std::shared_ptr<Pipeline> pipeline,
                           std::shared_ptr<const TfTransformer> transformer,
                           std::string world_frame,
                           FloatingPoint processing_retry_period)
    : node_(std::move(node)),
      pipeline_(std::move(pipeline)),
      transformer_(std::move(transformer)),
      world_frame_(std::move(world_frame)),
      processing_retry_timer_(rclcpp::create_timer(
          node_, node_->get_clock(),
          rclcpp::Duration::from_seconds(processing_retry_period),
          [this] { processQueue(/*wait_for_poses=*/true); })) {}

bool RosInputBase::keepWaitingForPose(uint64_t oldest_stamp,
                                      uint64_t newest_stamp,
                                      FloatingPoint max_wait_for_pose) {
  // NOTE: The newest measurement can have the lowest stamp, for example when a
  //       bag is played in a loop.
  const auto [min_stamp, max_stamp] = std::minmax(oldest_stamp, newest_stamp);
  return convert::nanoSecondsToSeconds(max_stamp - min_stamp) <=
         max_wait_for_pose;
}

void RosInputBase::warnAboutMissingPose(const std::string& sensor_frame,
                                        uint64_t stamp) const {
  RCLCPP_WARN_STREAM_THROTTLE(
      node_->get_logger(), *node_->get_clock(), 1000,
      "Dropping measurement from topic \""
          << getTopicName() << "\". The pose of its frame \"" << sensor_frame
          << "\" in world frame \"" << world_frame_ << "\" at time "
          << std::to_string(1e-9 * static_cast<double>(stamp))
          << " is not available.");
}

uint64_t RosInputBase::addTimeOffset(uint64_t stamp,
                                     FloatingPoint time_offset) {
  return stamp + static_cast<int64_t>(1e9 * time_offset);
}
}  // namespace wavemap
