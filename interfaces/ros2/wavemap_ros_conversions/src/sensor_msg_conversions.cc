#include "wavemap_ros_conversions/sensor_msg_conversions.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>

#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <wavemap/core/utils/logging.h>
#include <wavemap/core/utils/profile/profiler_interface.h>

#include "wavemap_ros_conversions/time_conversions.h"

namespace wavemap::convert {
namespace {
template <typename PixelT>
std::optional<Image<>> rosMsgToDepthImage(const sensor_msgs::msg::Image& msg,
                                          FloatingPoint depth_scale_factor) {
  if (msg.is_bigendian || msg.step % sizeof(PixelT) != 0 ||
      msg.step < msg.width * sizeof(PixelT) ||
      msg.data.size() < static_cast<size_t>(msg.height) * msg.step) {
    WAVEMAP_LOG(Warning) << "Ignoring malformed or big-endian depth image.";
    return std::nullopt;
  }

  using RowMajorData =
      Eigen::Matrix<PixelT, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;
  const Eigen::Map<const RowMajorData, Eigen::Unaligned, Eigen::OuterStride<>>
      msg_data(reinterpret_cast<const PixelT*>(msg.data.data()), msg.height,
               msg.width, Eigen::OuterStride<>(msg.step / sizeof(PixelT)));
  return Image<>{Image<>::Data{msg_data.transpose().unaryExpr(
      [depth_scale_factor](PixelT value) -> FloatingPoint {
        const auto depth = static_cast<FloatingPoint>(value);
        return std::isfinite(depth) ? depth_scale_factor * depth : 0.f;
      })}};
}

bool hasField(const sensor_msgs::msg::PointCloud2& msg, const std::string& name,
              uint8_t datatype) {
  // NOTE: All datatypes that we use are 4 bytes wide.
  const bool has_field = std::any_of(
      msg.fields.cbegin(), msg.fields.cend(), [&](const auto& field) {
        return field.name == name && field.datatype == datatype &&
               field.offset + 4u <= msg.point_step;
      });
  if (!has_field) {
    WAVEMAP_LOG(Warning) << "Ignoring point cloud whose field \"" << name
                         << "\" is missing or has an unsupported type.";
  }
  return has_field;
}
}  // namespace

std::optional<Image<>> rosMsgToDepthImage(const sensor_msgs::msg::Image& msg,
                                          FloatingPoint depth_scale_factor) {
  ProfilerZoneScoped;
  namespace encodings = sensor_msgs::image_encodings;
  if (msg.encoding == encodings::TYPE_32FC1) {
    return rosMsgToDepthImage<float>(msg, depth_scale_factor);
  }
  if (msg.encoding == encodings::TYPE_16UC1 ||
      msg.encoding == encodings::MONO16) {
    return rosMsgToDepthImage<uint16_t>(msg, depth_scale_factor);
  }
  WAVEMAP_LOG(Warning) << "Ignoring depth image with unsupported encoding \""
                       << msg.encoding << "\".";
  return std::nullopt;
}

std::optional<undistortion::StampedPointcloud> rosMsgToStampedPointcloud(
    const sensor_msgs::msg::PointCloud2& msg,
    const std::string& time_field_name) {
  ProfilerZoneScoped;
  using sensor_msgs::msg::PointField;
  if (!hasField(msg, "x", PointField::FLOAT32) ||
      !hasField(msg, "y", PointField::FLOAT32) ||
      !hasField(msg, "z", PointField::FLOAT32) ||
      (!time_field_name.empty() &&
       !hasField(msg, time_field_name, PointField::UINT32))) {
    return std::nullopt;
  }
  const size_t num_points = static_cast<size_t>(msg.height) * msg.width;
  if (msg.is_bigendian || msg.data.size() != num_points * msg.point_step) {
    WAVEMAP_LOG(Warning) << "Ignoring malformed or big-endian point cloud.";
    return std::nullopt;
  }

  undistortion::StampedPointcloud pointcloud{
      rosTimeToNanoSeconds(msg.header.stamp), msg.header.frame_id, num_points};
  sensor_msgs::PointCloud2ConstIterator<float> x_it(msg, "x");
  sensor_msgs::PointCloud2ConstIterator<float> y_it(msg, "y");
  sensor_msgs::PointCloud2ConstIterator<float> z_it(msg, "z");
  if (time_field_name.empty()) {
    for (; x_it != x_it.end(); ++x_it, ++y_it, ++z_it) {
      pointcloud.emplace(*x_it, *y_it, *z_it, 0u);
    }
  } else {
    sensor_msgs::PointCloud2ConstIterator<uint32_t> t_it(msg, time_field_name);
    for (; x_it != x_it.end(); ++x_it, ++y_it, ++z_it, ++t_it) {
      pointcloud.emplace(*x_it, *y_it, *z_it, *t_it);
    }
  }
  return pointcloud;
}

sensor_msgs::msg::PointCloud2 pointcloudToRosMsg(
    const Pointcloud<>& pointcloud, const std::string& frame_id,
    const builtin_interfaces::msg::Time& stamp) {
  ProfilerZoneScoped;
  sensor_msgs::msg::PointCloud2 msg;
  msg.header.frame_id = frame_id;
  msg.header.stamp = stamp;
  msg.is_dense = true;

  sensor_msgs::PointCloud2Modifier modifier(msg);
  modifier.setPointCloud2FieldsByString(1, "xyz");
  modifier.resize(pointcloud.size());
  sensor_msgs::PointCloud2Iterator<float> it(msg, "x");
  for (const auto& point : pointcloud) {
    it[0] = point.x();
    it[1] = point.y();
    it[2] = point.z();
    ++it;
  }
  return msg;
}
}  // namespace wavemap::convert
