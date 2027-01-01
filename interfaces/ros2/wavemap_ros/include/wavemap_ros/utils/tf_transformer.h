#ifndef WAVEMAP_ROS_UTILS_TF_TRANSFORMER_H_
#define WAVEMAP_ROS_UTILS_TF_TRANSFORMER_H_

#include <cstdint>
#include <optional>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <wavemap/core/common.h>

namespace wavemap {
/**
 * Looks up transforms from ROS TF, without waiting for them.
 */
class TfTransformer {
 public:
  //! Time for which transforms are kept, in seconds.
  static constexpr FloatingPoint kCacheDuration = 10.f;

  /**
   * @param listen_to_tf Whether to subscribe to /tf and /tf_static. If false,
   *                     the transforms must be added through getBuffer().
   */
  explicit TfTransformer(const rclcpp::Node::SharedPtr& node,
                         bool listen_to_tf = true);

  //! Get the pose of from_frame in to_frame at the given time, in nanoseconds.
  //! Returns an empty optional if it's not available (yet).
  std::optional<Transformation3D> lookupTransform(const std::string& to_frame,
                                                  const std::string& from_frame,
                                                  uint64_t timestamp) const;
  std::optional<Transformation3D> lookupLatestTransform(
      const std::string& to_frame, const std::string& from_frame) const;

  tf2_ros::Buffer& getBuffer() { return buffer_; }

 private:
  // NOTE: The buffer clears itself when the node's clock jumps back in time.
  tf2_ros::Buffer buffer_;
  // NOTE: The listener runs in its own thread, such that transforms keep coming
  //       in while the node is busy integrating measurements.
  std::optional<tf2_ros::TransformListener> listener_;
};
}  // namespace wavemap

#endif  // WAVEMAP_ROS_UTILS_TF_TRANSFORMER_H_
