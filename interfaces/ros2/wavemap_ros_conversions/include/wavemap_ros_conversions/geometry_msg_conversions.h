#ifndef WAVEMAP_ROS_CONVERSIONS_GEOMETRY_MSG_CONVERSIONS_H_
#define WAVEMAP_ROS_CONVERSIONS_GEOMETRY_MSG_CONVERSIONS_H_

#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <geometry_msgs/msg/transform.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <wavemap/core/common.h>

namespace wavemap::convert {
inline Point3D pointMsgToPoint3D(const geometry_msgs::msg::Point& msg) {
  return Eigen::Vector3d{msg.x, msg.y, msg.z}.cast<FloatingPoint>();
}

inline geometry_msgs::msg::Point point3DToPointMsg(const Point3D& point) {
  geometry_msgs::msg::Point msg;
  msg.x = point.x();
  msg.y = point.y();
  msg.z = point.z();
  return msg;
}

inline Vector3D vector3MsgToVector3D(const geometry_msgs::msg::Vector3& msg) {
  return Eigen::Vector3d{msg.x, msg.y, msg.z}.cast<FloatingPoint>();
}

inline geometry_msgs::msg::Vector3 vector3DToVector3Msg(
    const Vector3D& vector) {
  geometry_msgs::msg::Vector3 msg;
  msg.x = vector.x();
  msg.y = vector.y();
  msg.z = vector.z();
  return msg;
}

inline Rotation3D quaternionMsgToRotation3D(
    const geometry_msgs::msg::Quaternion& msg) {
  const Eigen::Quaterniond rotation{msg.w, msg.x, msg.y, msg.z};
  return Rotation3D{rotation.cast<FloatingPoint>()};
}

inline Transformation3D transformMsgToTransformation3D(
    const geometry_msgs::msg::Transform& msg) {
  return Transformation3D{quaternionMsgToRotation3D(msg.rotation),
                          vector3MsgToVector3D(msg.translation)};
}
}  // namespace wavemap::convert

#endif  // WAVEMAP_ROS_CONVERSIONS_GEOMETRY_MSG_CONVERSIONS_H_
