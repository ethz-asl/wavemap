#ifndef WAVEMAP_ROS_INPUTS_ROS_INPUT_FACTORY_H_
#define WAVEMAP_ROS_INPUTS_ROS_INPUT_FACTORY_H_

#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <wavemap/core/config/param.h>
#include <wavemap/pipeline/pipeline.h>

#include "wavemap_ros/inputs/ros_input_base.h"
#include "wavemap_ros/utils/tf_transformer.h"

namespace wavemap {
class RosInputFactory {
 public:
  //! Returns nullptr if the params are invalid or refer to a measurement
  //! integrator that is not in the pipeline.
  static std::unique_ptr<RosInputBase> create(
      const param::Value& params, rclcpp::Node::SharedPtr node,
      std::shared_ptr<Pipeline> pipeline,
      std::shared_ptr<const TfTransformer> transformer,
      std::string world_frame);
};
}  // namespace wavemap

#endif  // WAVEMAP_ROS_INPUTS_ROS_INPUT_FACTORY_H_
