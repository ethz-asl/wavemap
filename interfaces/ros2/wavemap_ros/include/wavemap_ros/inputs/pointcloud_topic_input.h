#ifndef WAVEMAP_ROS_INPUTS_POINTCLOUD_TOPIC_INPUT_H_
#define WAVEMAP_ROS_INPUTS_POINTCLOUD_TOPIC_INPUT_H_

#include <array>
#include <memory>
#include <optional>
#include <queue>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <wavemap/core/config/config_base.h>
#include <wavemap/core/config/string_list.h>
#include <wavemap/core/data_structure/pointcloud.h>
#include <wavemap/core/utils/undistortion/stamped_pointcloud.h>

#include "wavemap_ros/inputs/ros_input_base.h"

namespace wavemap {
struct PointcloudTopicType : public TypeSelector<PointcloudTopicType> {
  using TypeSelector<PointcloudTopicType>::TypeSelector;

  enum Id : TypeId { kPointCloud2, kOuster, kLivox };

  static constexpr std::array names = {"PointCloud2", "ouster", "livox"};
};

/**
 * Config struct for the pointcloud input handler.
 */
struct PointcloudTopicInputConfig
    : public ConfigBase<PointcloudTopicInputConfig, 11, PointcloudTopicType,
                        StringList> {
  //! Name of the ROS topic to subscribe to.
  std::string topic_name;
  //! Message type of the ROS topic to subscribe to. Use `ouster` or `livox` for
  //! pointclouds from the official drivers of these sensors, and `PointCloud2`
  //! for all others. The `livox` type is only available if wavemap was built
  //! with livox_ros_driver2.
  PointcloudTopicType topic_type = PointcloudTopicType::kPointCloud2;
  //! Queue length to use when subscribing to the ROS topic.
  int topic_queue_length = 10;

  //! Name(s) of the measurement integrator(s) used to integrate the
  //! measurements into the map.
  StringList measurement_integrator_names;

  //! Time period used to control the rate at which to retry getting the sensor
  //! pose when ROS TF lookups fail.
  Seconds<FloatingPoint> processing_retry_period = 0.05f;
  //! Maximum amount of time to wait for the sensor pose to become available
  //! when ROS TF lookups fail. Must be less than 10 seconds.
  Seconds<FloatingPoint> max_wait_for_pose = 1.f;

  //! The frame_id to use to look up the sensor pose using ROS TFs.
  //! Note that setting this is optional, when left blank the header.frame_id of
  //! the measurement's msg is used.
  std::string sensor_frame_id;
  //! Time offset to apply to the header.stamp of the measurement's msg when
  //! looking up its pose using ROS TFs. Can be used when the time offset is
  //! known (e.g. through calibration) but not corrected by the sensor's driver.
  Seconds<FloatingPoint> time_offset = 0.f;
  //! Whether to undistort each pointcloud based on the sensor's motion while it
  //! was captured. We strongly recommend turning this on, unless the robot's
  //! odometry is very jerky or the sensor's driver already performs motion
  //! undistortion. Only supported for topic types `ouster` and `livox`.
  bool undistort_motion = false;
  //! Number of time intervals into which each pointcloud is divided when
  //! performing motion undistortion. The sensor's pose is looked up using ROS
  //! TFs at the start and end of each interval, and interpolated in between.
  int num_undistortion_interpolation_intervals_per_cloud = 100;

  //! Name of the topic on which to republish the motion-undistorted
  //! pointclouds. Useful to share the undistorted pointclouds with other ROS
  //! nodes and for debugging. Disabled if not set.
  std::string undistorted_pointcloud_topic_name;

  static MemberMap memberMap;

  bool isValid(bool verbose) const override;
};

class PointcloudTopicInput : public RosInputBase {
 public:
  PointcloudTopicInput(const PointcloudTopicInputConfig& config,
                       rclcpp::Node::SharedPtr node,
                       std::shared_ptr<Pipeline> pipeline,
                       std::shared_ptr<const TfTransformer> transformer,
                       std::string world_frame);

  const std::string& getTopicName() const override {
    return config_.topic_name;
  }

  void processQueue(bool wait_for_poses) override;

 private:
  const PointcloudTopicInputConfig config_;

  // NOTE: The message type depends on the topic type.
  rclcpp::SubscriptionBase::SharedPtr pointcloud_sub_;
  template <typename MessageT>
  void subscribe();
  template <typename MessageT>
  void callback(const MessageT& msg);

  std::queue<undistortion::StampedPointcloud> pointcloud_queue_;
  std::optional<PosedPointcloud<>> getPosedPointcloud(
      undistortion::StampedPointcloud& pointcloud) const;

  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr
      undistorted_pointcloud_pub_;
  void publishUndistortedPointcloudIfEnabled(
      uint64_t stamp, const PosedPointcloud<>& pointcloud) const;
};
}  // namespace wavemap

#endif  // WAVEMAP_ROS_INPUTS_POINTCLOUD_TOPIC_INPUT_H_
