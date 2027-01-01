#ifndef WAVEMAP_ROS_INPUTS_IMPL_ROS_INPUT_BASE_INL_H_
#define WAVEMAP_ROS_INPUTS_IMPL_ROS_INPUT_BASE_INL_H_

#include <string>
#include <vector>

namespace wavemap {
template <typename MeasurementT>
void RosInputBase::runPipeline(const std::vector<std::string>& integrator_names,
                               const MeasurementT& measurement) {
  integration_timer_.start();
  pipeline_->runPipeline(integrator_names, measurement);
  integration_timer_.stop();
  RCLCPP_DEBUG_STREAM(node_->get_logger(),
                      "Processed measurement from topic \""
                          << getTopicName() << "\" in "
                          << integration_timer_.getLastEpisodeDuration()
                          << "s. Total processing time: "
                          << integration_timer_.getTotalDuration() << "s.");
}
}  // namespace wavemap

#endif  // WAVEMAP_ROS_INPUTS_IMPL_ROS_INPUT_BASE_INL_H_
