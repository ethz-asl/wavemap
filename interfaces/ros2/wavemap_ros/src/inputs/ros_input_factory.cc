#include "wavemap_ros/inputs/ros_input_factory.h"

#include <memory>
#include <string>
#include <utility>

#include <wavemap/core/utils/logging.h>

#include "wavemap_ros/inputs/depth_image_topic_input.h"
#include "wavemap_ros/inputs/pointcloud_topic_input.h"

namespace wavemap {
namespace {
template <typename InputT, typename ConfigT>
std::unique_ptr<RosInputBase> createInput(
    const param::Value& params, rclcpp::Node::SharedPtr node,
    std::shared_ptr<Pipeline> pipeline,
    std::shared_ptr<const TfTransformer> transformer, std::string world_frame) {
  const auto config = ConfigT::from(params);
  if (!config) {
    return nullptr;
  }
  for (const auto& name : config->measurement_integrator_names.value) {
    if (!pipeline->hasIntegrator(name)) {
      WAVEMAP_LOG(Error) << "Input for topic \"" << config->topic_name
                         << "\" uses unknown measurement integrator \"" << name
                         << "\".";
      return nullptr;
    }
  }
  return std::make_unique<InputT>(*config, std::move(node), std::move(pipeline),
                                  std::move(transformer),
                                  std::move(world_frame));
}
}  // namespace

std::unique_ptr<RosInputBase> RosInputFactory::create(
    const param::Value& params, rclcpp::Node::SharedPtr node,
    std::shared_ptr<Pipeline> pipeline,
    std::shared_ptr<const TfTransformer> transformer, std::string world_frame) {
  const auto type = RosInputType::from(params);
  if (!type) {
    return nullptr;
  }
  switch (type->toTypeId()) {
    case RosInputType::kPointcloudTopic:
      return createInput<PointcloudTopicInput, PointcloudTopicInputConfig>(
          params, std::move(node), std::move(pipeline), std::move(transformer),
          std::move(world_frame));
    case RosInputType::kDepthImageTopic:
      return createInput<DepthImageTopicInput, DepthImageTopicInputConfig>(
          params, std::move(node), std::move(pipeline), std::move(transformer),
          std::move(world_frame));
  }
  WAVEMAP_LOG(Error) << "Factory does not support input type \""
                     << type->toStr() << "\".";
  return nullptr;
}
}  // namespace wavemap
