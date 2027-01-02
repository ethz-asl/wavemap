#ifndef WAVEMAP_ROS_INPUTS_IMPL_ROS_INPUT_BASE_INL_H_
#define WAVEMAP_ROS_INPUTS_IMPL_ROS_INPUT_BASE_INL_H_

#include <functional>
#include <string>
#include <utility>
#include <vector>

#include <rclcpp/serialization.hpp>
#include <rosidl_runtime_cpp/traits.hpp>

namespace wavemap {
template <typename MessageT>
void RosInputBase::setMessageCallback(
    std::function<void(const MessageT&)> callback) {
  message_type_ = rosidl_generator_traits::name<MessageT>();
  serialized_message_callback_ =
      [callback = std::move(callback)](
          const rclcpp::SerializedMessage& serialized_msg) {
        MessageT msg;
        rclcpp::Serialization<MessageT>().deserialize_message(&serialized_msg,
                                                              &msg);
        callback(msg);
      };
}

template <typename MeasurementT>
void RosInputBase::runPipeline(const std::vector<std::string>& integrator_names,
                               const MeasurementT& measurement) {
  integration_timer_.start();
  pipeline_->runPipeline(integrator_names, measurement);
  integration_timer_.stop();
  ++num_integrated_measurements_;
  RCLCPP_DEBUG_STREAM(node_->get_logger(),
                      "Processed measurement from topic \""
                          << getTopicName() << "\" in "
                          << integration_timer_.getLastEpisodeDuration()
                          << "s. Total processing time: "
                          << integration_timer_.getTotalDuration() << "s.");
}
}  // namespace wavemap

#endif  // WAVEMAP_ROS_INPUTS_IMPL_ROS_INPUT_BASE_INL_H_
