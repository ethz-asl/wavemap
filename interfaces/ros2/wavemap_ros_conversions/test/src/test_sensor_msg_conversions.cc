#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include <gtest/gtest.h>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include "wavemap_ros_conversions/sensor_msg_conversions.h"

namespace wavemap {
using sensor_msgs::msg::PointCloud2;
using sensor_msgs::msg::PointField;

// Create an image that is 3 pixels wide and 2 pixels high, with padded rows
template <typename PixelT>
sensor_msgs::msg::Image createImageMsg(const std::string& encoding,
                                       const std::vector<PixelT>& pixels) {
  sensor_msgs::msg::Image msg;
  msg.encoding = encoding;
  msg.width = 3;
  msg.height = 2;
  msg.step = 4 * sizeof(PixelT);
  msg.data.resize(msg.height * msg.step, 0xFF);
  for (size_t row = 0; row < msg.height; ++row) {
    std::memcpy(&msg.data[row * msg.step], &pixels[row * msg.width],
                msg.width * sizeof(PixelT));
  }
  return msg;
}

TEST(DepthImageConversionTest, ConvertToMetersAndSwapAxes) {
  for (const std::string encoding : {"16UC1", "mono16"}) {
    const auto image = convert::rosMsgToDepthImage(
        createImageMsg<uint16_t>(encoding, {1000, 2000, 3000, 4000, 5000, 0}),
        1e-3f);
    ASSERT_TRUE(image);
    ASSERT_EQ(image->getDimensions(), Index2D(3, 2));
    EXPECT_FLOAT_EQ(image->at({0, 0}), 1.f);
    EXPECT_FLOAT_EQ(image->at({2, 0}), 3.f);
    EXPECT_FLOAT_EQ(image->at({0, 1}), 4.f);
    EXPECT_FLOAT_EQ(image->at({1, 1}), 5.f);
    EXPECT_FLOAT_EQ(image->at({2, 1}), 0.f);
  }
}

TEST(DepthImageConversionTest, SetPixelsThatAreNotFiniteToZero) {
  constexpr float kInf = std::numeric_limits<float>::infinity();
  const auto image = convert::rosMsgToDepthImage(
      createImageMsg<float>("32FC1", {1.f, std::nanf(""), 3.f, kInf, -kInf, 6}),
      1.f);
  ASSERT_TRUE(image);
  EXPECT_EQ(image->getData().reshaped(),
            (Eigen::VectorXf(6) << 1.f, 0.f, 3.f, 0.f, 0.f, 6.f).finished());
}

TEST(DepthImageConversionTest, RejectInvalidImages) {
  const auto valid_msg = createImageMsg<float>("32FC1", {1, 2, 3, 4, 5, 6});
  ASSERT_TRUE(convert::rosMsgToDepthImage(valid_msg, 1.f));

  auto msg = valid_msg;
  msg.encoding = "rgb8";
  EXPECT_FALSE(convert::rosMsgToDepthImage(msg, 1.f));

  msg = valid_msg;
  msg.is_bigendian = true;
  EXPECT_FALSE(convert::rosMsgToDepthImage(msg, 1.f));

  // Less data than announced
  msg = valid_msg;
  msg.data.pop_back();
  EXPECT_FALSE(convert::rosMsgToDepthImage(msg, 1.f));

  // Rows that are too short, or don't consist of whole pixels
  for (const uint32_t step : {0u, 8u, 13u}) {
    msg = valid_msg;
    msg.step = step;
    EXPECT_FALSE(convert::rosMsgToDepthImage(msg, 1.f)) << "step " << step;
  }
}

// Create a cloud with two points. The n-th field of point i is set to 10i + n.
PointCloud2 createPointcloudMsg(
    const std::vector<std::pair<std::string, uint8_t>>& fields) {
  PointCloud2 msg;
  msg.header.frame_id = "sensor";
  msg.header.stamp.sec = 100;
  msg.width = 2;
  msg.height = 1;
  for (const auto& [name, datatype] : fields) {
    auto& field = msg.fields.emplace_back();
    field.name = name;
    field.datatype = datatype;
    field.count = 1;
    field.offset = msg.point_step;
    msg.point_step += datatype == PointField::FLOAT64 ? 8 : 4;
  }
  msg.row_step = msg.width * msg.point_step;
  msg.data.resize(msg.row_step);
  for (size_t point_idx = 0; point_idx < msg.width; ++point_idx) {
    for (size_t field_idx = 0; field_idx < fields.size(); ++field_idx) {
      const size_t value = 10 * point_idx + field_idx;
      const auto& field = msg.fields[field_idx];
      if (field.datatype == PointField::FLOAT32) {
        sensor_msgs::PointCloud2Iterator<float> it(msg, field.name);
        it[point_idx * msg.point_step / 4] = static_cast<float>(value);
      } else if (field.datatype == PointField::UINT32) {
        sensor_msgs::PointCloud2Iterator<uint32_t> it(msg, field.name);
        it[point_idx * msg.point_step / 4] = static_cast<uint32_t>(value);
      }
    }
  }
  return msg;
}

TEST(PointcloudConversionTest, AcceptAnyFieldOrder) {
  const auto msg = createPointcloudMsg({{"z", PointField::FLOAT32},
                                        {"t", PointField::UINT32},
                                        {"y", PointField::FLOAT32},
                                        {"intensity", PointField::FLOAT64},
                                        {"x", PointField::FLOAT32}});
  const auto stamped_cloud = convert::rosMsgToStampedPointcloud(msg, "t");
  ASSERT_TRUE(stamped_cloud);
  EXPECT_EQ(stamped_cloud->getTimeBase(), 100'000'000'000u);
  EXPECT_EQ(stamped_cloud->getSensorFrame(), "sensor");
  ASSERT_EQ(stamped_cloud->getPoints().size(), 2);
  EXPECT_EQ((*stamped_cloud)[0].position, Point3D(4.f, 2.f, 0.f));
  EXPECT_EQ((*stamped_cloud)[0].time_offset, 1);
  EXPECT_EQ((*stamped_cloud)[1].position, Point3D(14.f, 12.f, 10.f));
  EXPECT_EQ((*stamped_cloud)[1].time_offset, 11);

  // The time offsets are zero unless a time field is specified
  const auto cloud = convert::rosMsgToStampedPointcloud(msg);
  ASSERT_TRUE(cloud);
  EXPECT_EQ((*cloud)[1].time_offset, 0);
}

TEST(PointcloudConversionTest, RejectInvalidPointclouds) {
  const auto valid_msg = createPointcloudMsg({{"x", PointField::FLOAT32},
                                              {"y", PointField::FLOAT32},
                                              {"z", PointField::FLOAT32}});
  ASSERT_TRUE(convert::rosMsgToStampedPointcloud(valid_msg));

  // Missing fields
  EXPECT_FALSE(convert::rosMsgToStampedPointcloud(PointCloud2{}));
  EXPECT_FALSE(convert::rosMsgToStampedPointcloud(createPointcloudMsg(
      {{"x", PointField::FLOAT32}, {"y", PointField::FLOAT32}})));
  EXPECT_FALSE(convert::rosMsgToStampedPointcloud(valid_msg, "t"));

  // Unsupported data type
  EXPECT_FALSE(convert::rosMsgToStampedPointcloud(
      createPointcloudMsg({{"x", PointField::FLOAT64},
                           {"y", PointField::FLOAT64},
                           {"z", PointField::FLOAT64}})));

  // Less data than announced
  auto msg = valid_msg;
  msg.data.pop_back();
  EXPECT_FALSE(convert::rosMsgToStampedPointcloud(msg));

  // Fields that lie outside of the points
  msg = valid_msg;
  msg.fields.back().offset = msg.point_step;
  EXPECT_FALSE(convert::rosMsgToStampedPointcloud(msg));
}

TEST(PointcloudConversionTest, PreservePointsInRoundTrip) {
  const std::vector<Point3D> points{{1.f, -2.f, 3.f}, {4.f, 5.f, -6.f}};
  const auto msg = convert::pointcloudToRosMsg(Pointcloud<>{points}, "odom",
                                               builtin_interfaces::msg::Time{});
  EXPECT_EQ(msg.header.frame_id, "odom");
  const auto cloud = convert::rosMsgToStampedPointcloud(msg);
  ASSERT_TRUE(cloud);
  ASSERT_EQ(cloud->getPoints().size(), points.size());
  for (size_t idx = 0; idx < points.size(); ++idx) {
    EXPECT_EQ((*cloud)[idx].position, points[idx]);
  }
}
}  // namespace wavemap
