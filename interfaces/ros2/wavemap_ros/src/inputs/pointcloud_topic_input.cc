#include "wavemap_ros/inputs/pointcloud_topic_input.h"

#include <memory>
#include <optional>
#include <string>
#include <utility>

#include <wavemap/core/utils/logging.h>
#include <wavemap/core/utils/profile/profiler_interface.h>
#include <wavemap_ros_conversions/sensor_msg_conversions.h>
#include <wavemap_ros_conversions/time_conversions.h>

#include "wavemap_ros/utils/pointcloud_undistortion.h"

#ifdef LIVOX_AVAILABLE
#include <livox_ros_driver2/msg/custom_msg.hpp>
#endif

namespace wavemap {
DECLARE_CONFIG_MEMBERS(PointcloudTopicInputConfig,
                       topic_name,
                       topic_type,
                       topic_queue_length,
                       measurement_integrator_names,
                       processing_retry_period,
                       max_wait_for_pose,
                       sensor_frame_id,
                       time_offset,
                       undistort_motion,
                       num_undistortion_interpolation_intervals_per_cloud,
                       undistorted_pointcloud_topic_name);

bool PointcloudTopicInputConfig::isValid(bool verbose) const {
  bool all_valid = true;

  all_valid &= IS_PARAM_NE(topic_name, "", verbose);
  all_valid &= IS_PARAM_TRUE(topic_type.isValid(), verbose);
  all_valid &= IS_PARAM_GT(topic_queue_length, 0, verbose);
  all_valid &= IS_PARAM_FALSE(measurement_integrator_names.empty(), verbose);
  all_valid &= IS_PARAM_GT(processing_retry_period, 0.f, verbose);
  all_valid &= IS_PARAM_GE(max_wait_for_pose, 0.f, verbose);
  all_valid &=
      IS_PARAM_LT(max_wait_for_pose, TfTransformer::kCacheDuration, verbose);
  all_valid &= IS_PARAM_GT(num_undistortion_interpolation_intervals_per_cloud,
                           0, verbose);

  if (undistort_motion && topic_type == PointcloudTopicType::kPointCloud2) {
    all_valid = false;
    if (verbose) {
      WAVEMAP_LOG(Warning) << "Motion undistortion is not supported for topic "
                              "type \""
                           << topic_type.toStr() << "\".";
    }
  }
#ifndef LIVOX_AVAILABLE
  if (topic_type == PointcloudTopicType::kLivox) {
    all_valid = false;
    if (verbose) {
      WAVEMAP_LOG(Warning) << "Livox support is not available. Please install "
                              "livox_ros_driver2 and rebuild wavemap_ros.";
    }
  }
#endif

  return all_valid;
}

namespace {
std::optional<undistortion::StampedPointcloud> toStampedPointcloud(
    const sensor_msgs::msg::PointCloud2& msg,
    const PointcloudTopicInputConfig& config) {
  // NOTE: Only pointclouds from Ouster's driver are undistorted in this case,
  //       since the config is otherwise invalid.
  return convert::rosMsgToStampedPointcloud(msg,
                                            config.undistort_motion ? "t" : "");
}

#ifdef LIVOX_AVAILABLE
std::optional<undistortion::StampedPointcloud> toStampedPointcloud(
    const livox_ros_driver2::msg::CustomMsg& msg,
    const PointcloudTopicInputConfig& /*config*/) {
  undistortion::StampedPointcloud pointcloud{msg.timebase, msg.header.frame_id,
                                             msg.points.size()};
  for (const auto& point : msg.points) {
    pointcloud.emplace(point.x, point.y, point.z, point.offset_time);
  }
  return pointcloud;
}
#endif
}  // namespace

PointcloudTopicInput::PointcloudTopicInput(
    const PointcloudTopicInputConfig& config, rclcpp::Node::SharedPtr node,
    std::shared_ptr<Pipeline> pipeline,
    std::shared_ptr<const TfTransformer> transformer, std::string world_frame)
    : RosInputBase(std::move(node), std::move(pipeline), std::move(transformer),
                   std::move(world_frame), config.processing_retry_period),
      config_(config.checkValid()) {
  if (config_.topic_type == PointcloudTopicType::kLivox) {
#ifdef LIVOX_AVAILABLE
    subscribe<livox_ros_driver2::msg::CustomMsg>();
#endif
  } else {
    subscribe<sensor_msgs::msg::PointCloud2>();
  }

  if (!config_.undistorted_pointcloud_topic_name.empty()) {
    undistorted_pointcloud_pub_ =
        node_->create_publisher<sensor_msgs::msg::PointCloud2>(
            config_.undistorted_pointcloud_topic_name,
            config_.topic_queue_length);
  }
}

template <typename MessageT>
void PointcloudTopicInput::subscribe() {
  setMessageCallback<MessageT>([this](const MessageT& msg) { callback(msg); });
  // NOTE: Sensor drivers usually publish with best effort reliability, which
  //       subscribers that ask for reliable transmission would not receive.
  pointcloud_sub_ = node_->create_subscription<MessageT>(
      config_.topic_name,
      rclcpp::SensorDataQoS().keep_last(config_.topic_queue_length),
      [this](const typename MessageT::ConstSharedPtr msg) { callback(*msg); });
}

template <typename MessageT>
void PointcloudTopicInput::callback(const MessageT& msg) {
  auto pointcloud = toStampedPointcloud(msg, config_);
  if (!pointcloud) {
    return;
  }
  if (pointcloud->getPoints().empty()) {
    RCLCPP_WARN_STREAM(node_->get_logger(),
                       "Skipping empty pointcloud from topic \""
                           << config_.topic_name << "\".");
    return;
  }
  pointcloud->getTimeBase() =
      addTimeOffset(pointcloud->getTimeBase(), config_.time_offset);
  if (!config_.sensor_frame_id.empty()) {
    pointcloud->getSensorFrame() = config_.sensor_frame_id;
  }
  pointcloud_queue_.emplace(*std::move(pointcloud));
  processQueue(/*wait_for_poses=*/true);
}

void PointcloudTopicInput::processQueue(bool wait_for_poses) {
  ProfilerZoneScoped;
  while (!pointcloud_queue_.empty()) {
    auto& oldest_pointcloud = pointcloud_queue_.front();
    if (const auto posed_pointcloud = getPosedPointcloud(oldest_pointcloud);
        posed_pointcloud) {
      runPipeline(config_.measurement_integrator_names, *posed_pointcloud);
      publishUndistortedPointcloudIfEnabled(oldest_pointcloud.getMedianTime(),
                                            *posed_pointcloud);
      ProfilerFrameMarkNamed("Pointcloud");
    } else if (wait_for_poses &&
               keepWaitingForPose(oldest_pointcloud.getTimeBase(),
                                  pointcloud_queue_.back().getTimeBase(),
                                  config_.max_wait_for_pose)) {
      return;
    } else {
      warnAboutMissingPose(oldest_pointcloud.getSensorFrame(),
                           oldest_pointcloud.getTimeBase());
    }
    pointcloud_queue_.pop();
  }
}

std::optional<PosedPointcloud<>> PointcloudTopicInput::getPosedPointcloud(
    undistortion::StampedPointcloud& pointcloud) const {
  if (config_.undistort_motion) {
    return undistortPointcloud(
        *transformer_, pointcloud, world_frame_,
        config_.num_undistortion_interpolation_intervals_per_cloud);
  }

  const auto T_W_C = transformer_->lookupTransform(
      world_frame_, pointcloud.getSensorFrame(), pointcloud.getTimeBase());
  if (!T_W_C) {
    return std::nullopt;
  }
  PosedPointcloud<> posed_pointcloud(*T_W_C);
  posed_pointcloud.resize(pointcloud.getPoints().size());
  for (size_t idx = 0; idx < pointcloud.getPoints().size(); ++idx) {
    posed_pointcloud[idx] = pointcloud[idx].position;
  }
  return posed_pointcloud;
}

void PointcloudTopicInput::publishUndistortedPointcloudIfEnabled(
    uint64_t stamp, const PosedPointcloud<>& pointcloud) const {
  ProfilerZoneScoped;
  if (!undistorted_pointcloud_pub_ ||
      undistorted_pointcloud_pub_->get_subscription_count() == 0) {
    return;
  }
  undistorted_pointcloud_pub_->publish(
      convert::pointcloudToRosMsg(pointcloud.getPointsGlobal(), world_frame_,
                                  convert::nanoSecondsToRosTime(stamp)));
}
}  // namespace wavemap
