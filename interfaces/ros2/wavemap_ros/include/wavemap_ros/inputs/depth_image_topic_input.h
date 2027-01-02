#ifndef WAVEMAP_ROS_INPUTS_DEPTH_IMAGE_TOPIC_INPUT_H_
#define WAVEMAP_ROS_INPUTS_DEPTH_IMAGE_TOPIC_INPUT_H_

#include <cstdint>
#include <memory>
#include <queue>
#include <string>

#include <image_transport/image_transport.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <wavemap/core/config/config_base.h>
#include <wavemap/core/config/string_list.h>
#include <wavemap/core/data_structure/image.h>

#include "wavemap_ros/inputs/ros_input_base.h"

namespace wavemap {
/**
 * Config struct for the depth image input handler.
 */
struct DepthImageTopicInputConfig
    : public ConfigBase<DepthImageTopicInputConfig, 9, StringList> {
  //! Name of the ROS topic to subscribe to.
  std::string topic_name;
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
  //! Name of the image_transport to use when subscribing to the depth image
  //! topic, for example `raw` or `compressedDepth`.
  std::string image_transport_hints = "raw";
  //! Scale factor used to convert the depth image's values to meters.
  FloatingPoint depth_scale_factor = 1.f;
  //! Time offset to apply to the header.stamp of the measurement's msg when
  //! looking up its pose using ROS TFs. Can be used when the time offset is
  //! known (e.g. through calibration) but not corrected by the sensor's driver.
  Seconds<FloatingPoint> time_offset = 0.f;

  static MemberMap memberMap;

  bool isValid(bool verbose) const override;
};

class DepthImageTopicInput : public RosInputBase {
 public:
  DepthImageTopicInput(const DepthImageTopicInputConfig& config,
                       rclcpp::Node::SharedPtr node,
                       std::shared_ptr<Pipeline> pipeline,
                       std::shared_ptr<const TfTransformer> transformer,
                       std::string world_frame);

  const std::string& getTopicName() const override {
    return config_.topic_name;
  }

  void processQueue(bool wait_for_poses) override;

 private:
  const DepthImageTopicInputConfig config_;

  image_transport::Subscriber depth_image_sub_;
  void callback(const sensor_msgs::msg::Image& msg);

  struct StampedDepthImage {
    //! Time at which the image was captured, in nanoseconds.
    uint64_t stamp;
    std::string sensor_frame;
    Image<> image;
  };
  std::queue<StampedDepthImage> depth_image_queue_;
};
}  // namespace wavemap

#endif  // WAVEMAP_ROS_INPUTS_DEPTH_IMAGE_TOPIC_INPUT_H_
