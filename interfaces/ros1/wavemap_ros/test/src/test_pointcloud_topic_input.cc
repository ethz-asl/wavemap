#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <gtest/gtest.h>
#include <ros/ros.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <wavemap/core/map/hashed_blocks.h>

#include "wavemap_ros/inputs/pointcloud_topic_input.h"

namespace wavemap {
using sensor_msgs::PointCloud2;
using sensor_msgs::PointField;

class PointcloudTopicInputTest : public ::testing::Test {
 protected:
  const std::shared_ptr<HashedBlocks> map_ =
      std::make_shared<HashedBlocks>(MapBaseConfig{});

  // Create a pointcloud with a single point
  static PointCloud2 createPointcloud(
      const std::vector<std::pair<std::string, int>>& fields) {
    PointCloud2 msg;
    msg.header.stamp = ros::Time(100.0);
    msg.header.frame_id = "odom";
    msg.width = 1;
    msg.height = 1;
    for (const auto& [name, datatype] : fields) {
      PointField& field = msg.fields.emplace_back();
      field.name = name;
      field.datatype = datatype;
      field.count = 1;
      field.offset = msg.point_step;
      msg.point_step += datatype == PointField::FLOAT64 ? 8 : 4;
    }
    msg.row_step = msg.point_step;
    msg.data.resize(msg.point_step);
    for (const auto& field : msg.fields) {
      if (field.name == "x") {
        *sensor_msgs::PointCloud2Iterator<float>(msg, "x") = 2.05f;
      }
    }
    return msg;
  }

  // Returns true if the pointcloud was integrated into the map
  bool integrate(const PointCloud2& msg) {
    const param::Map integration_method{
        {"type", param::Value{std::string{"ray_tracing_integrator"}}}};
    auto pipeline = std::make_shared<Pipeline>(map_);
    EXPECT_TRUE(pipeline->addIntegrator(
        "integrator",
        param::Value{param::Map{
            {"integration_method", param::Value{integration_method}}}}));
    PointcloudTopicInputConfig config;
    config.topic_name = "unused";
    config.measurement_integrator_names =
        std::vector<std::string>{"integrator"};
    config.processing_retry_period = 0.01f;
    PointcloudTopicInput input(config, pipeline,
                               std::make_shared<TfTransformer>(), "odom", {},
                               ros::NodeHandle{"~"});

    map_->clear();
    input.callback(msg);
    const ros::WallTime deadline = ros::WallTime::now() + ros::WallDuration(1);
    while (map_->empty() && ros::WallTime::now() < deadline) {
      ros::spinOnce();
      ros::WallDuration(0.01).sleep();
    }
    return !map_->empty();
  }
};

TEST_F(PointcloudTopicInputTest, AcceptAnyFieldOrder) {
  EXPECT_TRUE(integrate(createPointcloud({{"x", PointField::FLOAT32},
                                          {"y", PointField::FLOAT32},
                                          {"z", PointField::FLOAT32}})));
  EXPECT_TRUE(integrate(createPointcloud({{"z", PointField::FLOAT32},
                                          {"intensity", PointField::FLOAT32},
                                          {"y", PointField::FLOAT32},
                                          {"x", PointField::FLOAT32}})));
}

TEST_F(PointcloudTopicInputTest, RejectMalformedPointclouds) {
  // Missing fields
  EXPECT_FALSE(integrate(createPointcloud({{"x", PointField::FLOAT32}})));
  EXPECT_FALSE(integrate(createPointcloud(
      {{"x", PointField::FLOAT32}, {"y", PointField::FLOAT32}})));

  // Unsupported data type
  EXPECT_FALSE(integrate(createPointcloud({{"x", PointField::FLOAT64},
                                           {"y", PointField::FLOAT64},
                                           {"z", PointField::FLOAT64}})));

  // Less data than announced
  auto msg = createPointcloud({{"x", PointField::FLOAT32},
                               {"y", PointField::FLOAT32},
                               {"z", PointField::FLOAT32}});
  msg.data.resize(msg.point_step - 1);
  EXPECT_FALSE(integrate(msg));
}
}  // namespace wavemap
