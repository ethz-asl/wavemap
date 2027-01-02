#include "wavemap_ros/utils/tf_transformer.h"

#include <chrono>
#include <optional>
#include <string>

#include <tf2/exceptions.hpp>
#include <tf2/time.hpp>
#include <wavemap_ros_conversions/geometry_msg_conversions.h>

namespace wavemap {
namespace {
std::optional<Transformation3D> lookup(const tf2::BufferCore& buffer,
                                       const std::string& to_frame,
                                       const std::string& from_frame,
                                       tf2::TimePoint time) {
  try {
    return convert::transformMsgToTransformation3D(
        buffer.lookupTransform(to_frame, from_frame, time).transform);
  } catch (const tf2::TransformException&) {
    return std::nullopt;
  }
}
}  // namespace

TfTransformer::TfTransformer(const rclcpp::Node::SharedPtr& node,
                             bool listen_to_tf)
    : buffer_(node->get_clock(), tf2::durationFromSec(kCacheDuration)) {
  if (listen_to_tf) {
    listener_.emplace(buffer_, node);
  }
}

std::optional<Transformation3D> TfTransformer::lookupTransform(
    const std::string& to_frame, const std::string& from_frame,
    uint64_t timestamp) const {
  return lookup(buffer_, to_frame, from_frame,
                tf2::TimePoint{std::chrono::nanoseconds{timestamp}});
}

std::optional<Transformation3D> TfTransformer::lookupLatestTransform(
    const std::string& to_frame, const std::string& from_frame) const {
  return lookup(buffer_, to_frame, from_frame, tf2::TimePointZero);
}
}  // namespace wavemap
