#include "wavemap_ros/inputs/depth_image_topic_input.h"

#include <memory>
#include <string>
#include <utility>

#include <rclcpp/version.h>
#include <wavemap/core/utils/profile/profiler_interface.h>
#include <wavemap_ros_conversions/sensor_msg_conversions.h>
#include <wavemap_ros_conversions/time_conversions.h>

namespace wavemap {
DECLARE_CONFIG_MEMBERS(DepthImageTopicInputConfig,
                       topic_name,
                       topic_queue_length,
                       measurement_integrator_names,
                       processing_retry_period,
                       max_wait_for_pose,
                       sensor_frame_id,
                       image_transport_hints,
                       depth_scale_factor,
                       time_offset);

bool DepthImageTopicInputConfig::isValid(bool verbose) const {
  bool all_valid = true;

  all_valid &= IS_PARAM_NE(topic_name, "", verbose);
  all_valid &= IS_PARAM_GT(topic_queue_length, 0, verbose);
  all_valid &= IS_PARAM_FALSE(measurement_integrator_names.empty(), verbose);
  all_valid &= IS_PARAM_GT(processing_retry_period, 0.f, verbose);
  all_valid &= IS_PARAM_GE(max_wait_for_pose, 0.f, verbose);
  all_valid &=
      IS_PARAM_LT(max_wait_for_pose, TfTransformer::kCacheDuration, verbose);
  all_valid &= IS_PARAM_NE(image_transport_hints, "", verbose);
  all_valid &= IS_PARAM_GT(depth_scale_factor, 0.f, verbose);

  return all_valid;
}

DepthImageTopicInput::DepthImageTopicInput(
    const DepthImageTopicInputConfig& config, rclcpp::Node::SharedPtr node,
    std::shared_ptr<Pipeline> pipeline,
    std::shared_ptr<const TfTransformer> transformer, std::string world_frame)
    : RosInputBase(std::move(node), std::move(pipeline), std::move(transformer),
                   std::move(world_frame), config.processing_retry_period),
      config_(config.checkValid()) {
  setMessageCallback<sensor_msgs::msg::Image>(
      [this](const sensor_msgs::msg::Image& msg) { callback(msg); });
  const auto qos =
      rclcpp::SensorDataQoS().keep_last(config_.topic_queue_length);
  const auto image_callback =
      [this](const sensor_msgs::msg::Image::ConstSharedPtr& msg) {
        callback(*msg);
      };
#if RCLCPP_VERSION_GTE(32, 0, 0)
  depth_image_sub_ = image_transport::create_subscription(
      *node_, config_.topic_name, image_callback, config_.image_transport_hints,
      qos);
#else  // ROS2 Jazzy
  depth_image_sub_ = image_transport::create_subscription(
      node_.get(), config_.topic_name, image_callback,
      config_.image_transport_hints, qos.get_rmw_qos_profile());
#endif
}

void DepthImageTopicInput::callback(const sensor_msgs::msg::Image& msg) {
  auto image = convert::rosMsgToDepthImage(msg, config_.depth_scale_factor);
  if (!image) {
    return;
  }
  depth_image_queue_.push(
      {addTimeOffset(convert::rosTimeToNanoSeconds(msg.header.stamp),
                     config_.time_offset),
       config_.sensor_frame_id.empty() ? msg.header.frame_id
                                       : config_.sensor_frame_id,
       *std::move(image)});
  processQueue(/*wait_for_poses=*/true);
}

void DepthImageTopicInput::processQueue(bool wait_for_poses) {
  ProfilerZoneScoped;
  while (!depth_image_queue_.empty()) {
    auto& oldest_image = depth_image_queue_.front();
    if (const auto T_W_C = transformer_->lookupTransform(
            world_frame_, oldest_image.sensor_frame, oldest_image.stamp);
        T_W_C) {
      runPipeline(config_.measurement_integrator_names,
                  PosedImage<>{*T_W_C, std::move(oldest_image.image)});
      ProfilerFrameMarkNamed("DepthImage");
    } else if (wait_for_poses &&
               keepWaitingForPose(oldest_image.stamp,
                                  depth_image_queue_.back().stamp,
                                  config_.max_wait_for_pose)) {
      return;
    } else {
      warnAboutMissingPose(oldest_image.sensor_frame, oldest_image.stamp);
    }
    depth_image_queue_.pop();
  }
}
}  // namespace wavemap
