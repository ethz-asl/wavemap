#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <wavemap_ros_conversions/sensor_msg_conversions.h>

#include "wavemap_ros/ros_server.h"
#include "wavemap_ros/test/ros_test_base.h"

namespace wavemap {
class RosInputTest : public RosTestBase {
 protected:
  const std::string kSensorFrame = "sensor";

  // Create a server with one input, where settings is added to its config
  std::unique_ptr<RosServer> createServerWithInput(
      const std::string& input_type, const std::string& settings = "") const {
    return createServer(R"(
        map:
          type: hashed_chunked_wavelet_octree
          min_cell_width: {meters: 0.1}
        measurement_integrators:
          lidar: {integration_method: {type: ray_tracing_integrator}}
          camera:
            projection_model: {type: pinhole_camera_projector, width: 64,
                               height: 48, fx: 50, fy: 50, cx: 32, cy: 24}
            measurement_model: {type: continuous_ray,
                                range_sigma: {meters: 0.05}}
            integration_method: {type: hashed_chunked_wavelet_integrator,
                                 min_range: {meters: 0.5},
                                 max_range: {meters: 5.0}}
        inputs:
          - {type: )" + input_type +
                        ", topic_name: measurements, " + settings + "}");
  }
  std::unique_ptr<RosServer> createServerWithPointcloudInput(
      const std::string& settings = "") const {
    return createServerWithInput(
        "pointcloud_topic", "measurement_integrator_names: lidar, " + settings);
  }

  template <typename MessageT>
  void publish(const MessageT& msg) {
    const auto publisher =
        std::dynamic_pointer_cast<rclcpp::Publisher<MessageT>>(
            publisher_ ? publisher_
                       : node_->create_publisher<MessageT>(
                             "measurements", rclcpp::SensorDataQoS()));
    publisher_ = publisher;
    ASSERT_TRUE(
        spinUntil([&] { return 0 < publisher->get_subscription_count(); }));
    publisher->publish(msg);
  }

  // Create a pointcloud with a single point, along the sensor's x-axis
  sensor_msgs::msg::PointCloud2 createPointcloud(double time,
                                                 FloatingPoint x) const {
    return convert::pointcloudToRosMsg(
        Pointcloud<>(std::vector<Point3D>{{x, 0.05f, 0.05f}}), kSensorFrame,
        rclcpp::Time(static_cast<int64_t>(time * 1e9)));
  }

  static bool isOccupied(RosServer& server, const Index3D& cell) {
    return 0.1f < server.getMap()->getCellValue(cell);
  }

 private:
  rclcpp::PublisherBase::SharedPtr publisher_;
};

TEST_F(RosInputTest, IntegratePointcloudOncePoseIsAvailable) {
  const auto server = createServerWithPointcloudInput();
  ASSERT_TRUE(server);
  publish(createPointcloud(100.0, 2.05f));
  // NOTE: The second pointcloud doesn't have a pose yet either.
  publish(createPointcloud(100.1, 4.05f));
  const auto start_time = std::chrono::steady_clock::now();
  ASSERT_TRUE(spinUntil([&] {
    return start_time + std::chrono::milliseconds(100) <
           std::chrono::steady_clock::now();
  }));
  EXPECT_TRUE(server->getMap()->empty());

  addPose(server->getTransformer(), kSensorFrame, 100.0, {1.f, 0.f, 0.f});
  ASSERT_TRUE(spinUntil([&] { return isOccupied(*server, {30, 0, 0}); }));
  EXPECT_FALSE(isOccupied(*server, {50, 0, 0}));
  addPose(server->getTransformer(), kSensorFrame, 100.1, {1.f, 0.f, 0.f});
  EXPECT_TRUE(spinUntil([&] { return isOccupied(*server, {50, 0, 0}); }));
}

TEST_F(RosInputTest, DropPointcloudsWhosePoseNeverBecomesAvailable) {
  const auto server = createServerWithPointcloudInput();
  ASSERT_TRUE(server);
  addPose(server->getTransformer(), kSensorFrame, 100.0, {0.f, 0.f, 0.f});
  addPose(server->getTransformer(), kSensorFrame, 102.0, {0.f, 0.f, 0.f});
  // NOTE: The first pointcloud is from before the first pose.
  publish(createPointcloud(99.0, 2.05f));
  publish(createPointcloud(101.0, 4.05f));
  ASSERT_TRUE(spinUntil([&] { return isOccupied(*server, {40, 0, 0}); }));
  EXPECT_FALSE(isOccupied(*server, {20, 0, 0}));
}

TEST_F(RosInputTest, ApplyTimeOffsetAndSensorFrame) {
  const auto server = createServerWithPointcloudInput(
      "time_offset: {seconds: -0.5}, sensor_frame_id: calibrated_sensor");
  ASSERT_TRUE(server);
  // NOTE: The sensor moves along the x-axis at 1m/s.
  addPose(server->getTransformer(), "calibrated_sensor", 100.0,
          {0.f, 0.f, 0.f});
  addPose(server->getTransformer(), "calibrated_sensor", 101.0,
          {1.f, 0.f, 0.f});
  publish(createPointcloud(101.0, 2.05f));
  EXPECT_TRUE(spinUntil([&] { return isOccupied(*server, {25, 0, 0}); }));
}

TEST_F(RosInputTest, UndistortOusterPointclouds) {
  const auto server = createServerWithPointcloudInput(
      "topic_type: ouster, undistort_motion: true, "
      "undistorted_pointcloud_topic_name: undistorted");
  ASSERT_TRUE(server);
  // NOTE: The sensor moves along the x-axis at 10m/s.
  addPose(server->getTransformer(), kSensorFrame, 100.0, {0.f, 0.f, 0.f});
  addPose(server->getTransformer(), kSensorFrame, 101.0, {10.f, 0.f, 0.f});

  sensor_msgs::msg::PointCloud2::ConstSharedPtr undistorted_msg;
  const auto sub = node_->create_subscription<sensor_msgs::msg::PointCloud2>(
      "undistorted", 10,
      [&](const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
        undistorted_msg = msg;
      });
  ASSERT_TRUE(spinUntil([&] { return 0 < sub->get_publisher_count(); }));

  // Observe the same point from the start and the end of the trajectory
  using sensor_msgs::msg::PointField;
  sensor_msgs::msg::PointCloud2 msg;
  msg.header.stamp = rclcpp::Time(100, 400000000);
  msg.header.frame_id = kSensorFrame;
  sensor_msgs::PointCloud2Modifier modifier(msg);
  modifier.setPointCloud2Fields(
      4, "x", 1, PointField::FLOAT32, "y", 1, PointField::FLOAT32, "z", 1,
      PointField::FLOAT32, "t", 1, PointField::UINT32);
  modifier.resize(2);
  sensor_msgs::PointCloud2Iterator<float> x_it(msg, "x");
  sensor_msgs::PointCloud2Iterator<uint32_t> t_it(msg, "t");
  x_it[0] = 6.f;
  t_it[0] = 0;
  (x_it + 1)[0] = 5.f;
  (t_it + 1)[0] = 100000000;
  publish(msg);

  ASSERT_TRUE(spinUntil([&] { return undistorted_msg != nullptr; }));
  EXPECT_EQ(undistorted_msg->header.frame_id, kWorldFrame);
  const auto pointcloud = convert::rosMsgToStampedPointcloud(*undistorted_msg);
  ASSERT_TRUE(pointcloud);
  ASSERT_EQ(pointcloud->getPoints().size(), 2);
  for (const auto& point : pointcloud->getPoints()) {
    EXPECT_NEAR(point.position.x(), 10.f, 1e-3f);
  }
}

TEST_F(RosInputTest, IntegrateDepthImages) {
  const auto server = createServerWithInput(
      "depth_image_topic",
      "measurement_integrator_names: camera, depth_scale_factor: 0.001");
  ASSERT_TRUE(server);
  addPose(server->getTransformer(), kSensorFrame, 100.0, {0.f, 0.f, 0.f});

  // Observe a wall at 2m
  sensor_msgs::msg::Image msg;
  msg.header.stamp = rclcpp::Time(100, 0);
  msg.header.frame_id = kSensorFrame;
  msg.encoding = "16UC1";
  msg.width = 64;
  msg.height = 48;
  msg.step = 2 * msg.width;
  for (size_t idx = 0; idx < msg.width * msg.height; ++idx) {
    constexpr uint16_t kDepth = 2000;
    msg.data.emplace_back(kDepth & 0xFF);
    msg.data.emplace_back(kDepth >> 8);
  }
  publish(msg);

  ASSERT_TRUE(spinUntil([&] { return isOccupied(*server, {0, 0, 20}); }));
  EXPECT_LT(server->getMap()->getCellValue({0, 0, 10}), -0.1f);
  EXPECT_NEAR(server->getMap()->getCellValue({0, 0, 40}), 0.f, 1e-6f);
}
}  // namespace wavemap
