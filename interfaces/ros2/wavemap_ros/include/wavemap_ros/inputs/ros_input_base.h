#ifndef WAVEMAP_ROS_INPUTS_ROS_INPUT_BASE_H_
#define WAVEMAP_ROS_INPUTS_ROS_INPUT_BASE_H_

#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <wavemap/core/common.h>
#include <wavemap/core/config/type_selector.h>
#include <wavemap/core/utils/time/stopwatch.h>
#include <wavemap/pipeline/pipeline.h>

#include "wavemap_ros/utils/tf_transformer.h"

namespace wavemap {
struct RosInputType : public TypeSelector<RosInputType> {
  using TypeSelector<RosInputType>::TypeSelector;

  enum Id : TypeId { kPointcloudTopic, kDepthImageTopic };

  static constexpr std::array names = {"pointcloud_topic", "depth_image_topic"};
};

/**
 * Base class for inputs that subscribe to a topic, queue its measurements until
 * the sensor's pose is available and then integrate them into the map.
 */
class RosInputBase {
 public:
  /**
   * @param processing_retry_period Time between attempts to process the queue,
   *                                in seconds.
   */
  RosInputBase(rclcpp::Node::SharedPtr node, std::shared_ptr<Pipeline> pipeline,
               std::shared_ptr<const TfTransformer> transformer,
               std::string world_frame, FloatingPoint processing_retry_period);
  virtual ~RosInputBase() = default;

  // Not copyable, since the callbacks capture a pointer to the input
  RosInputBase(const RosInputBase&) = delete;
  RosInputBase& operator=(const RosInputBase&) = delete;

  virtual const std::string& getTopicName() const = 0;

 protected:
  const rclcpp::Node::SharedPtr node_;
  const std::shared_ptr<Pipeline> pipeline_;
  const std::shared_ptr<const TfTransformer> transformer_;
  const std::string world_frame_;

  //! Integrate all queued measurements whose pose is available.
  virtual void processQueue() = 0;

  //! Integrate a measurement, run the map operations and log the duration.
  template <typename MeasurementT>
  void runPipeline(const std::vector<std::string>& integrator_names,
                   const MeasurementT& measurement);

  /**
   * Decide what to do with the oldest queued measurement if its pose is not
   * available.
   * @param oldest_stamp Time of the oldest queued measurement, in nanoseconds.
   * @param newest_stamp Time of the newest queued measurement, in nanoseconds.
   * @param max_wait_for_pose Maximum time difference between the two, in
   *                          seconds.
   * @return True to keep waiting, and false to drop the measurement.
   */
  bool keepWaitingForPose(const std::string& sensor_frame,
                          uint64_t oldest_stamp, uint64_t newest_stamp,
                          FloatingPoint max_wait_for_pose) const;

  //! Add an offset in seconds to a timestamp in nanoseconds.
  static uint64_t addTimeOffset(uint64_t stamp, FloatingPoint time_offset);

 private:
  const rclcpp::TimerBase::SharedPtr processing_retry_timer_;
  Stopwatch integration_timer_;
};
}  // namespace wavemap

#include "wavemap_ros/inputs/impl/ros_input_base_inl.h"

#endif  // WAVEMAP_ROS_INPUTS_ROS_INPUT_BASE_H_
