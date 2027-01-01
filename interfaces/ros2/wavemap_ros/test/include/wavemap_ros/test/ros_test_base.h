#ifndef WAVEMAP_ROS_TEST_ROS_TEST_BASE_H_
#define WAVEMAP_ROS_TEST_ROS_TEST_BASE_H_

#include <chrono>
#include <memory>
#include <string>
#include <thread>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <wavemap/core/common.h>
#include <wavemap_ros_conversions/config_conversions.h>

#include "wavemap_ros/ros_server.h"
#include "wavemap_ros/utils/tf_transformer.h"

namespace wavemap {
class RosTestBase : public ::testing::Test {
 protected:
  const std::string kWorldFrame = "odom";

  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  RosTestBase() { executor_.add_node(node_); }

  const rclcpp::Node::SharedPtr node_ =
      std::make_shared<rclcpp::Node>("wavemap");

  // Create a server that gets its transforms from addPose instead of /tf
  std::unique_ptr<RosServer> createServer(const std::string& yaml) const {
    const auto params = convert::yamlStringToParams(yaml);
    return params ? RosServer::create(node_, *params, /*listen_to_tf=*/false)
                  : nullptr;
  }

  // Add the pose of a frame with respect to the world frame
  void addPose(TfTransformer& transformer, const std::string& frame,
               double time, const Point3D& position) const {
    geometry_msgs::msg::TransformStamped msg;
    msg.header.stamp = rclcpp::Time(static_cast<int64_t>(time * 1e9));
    msg.header.frame_id = kWorldFrame;
    msg.child_frame_id = frame;
    msg.transform.translation.x = position.x();
    msg.transform.translation.y = position.y();
    msg.transform.translation.z = position.z();
    msg.transform.rotation.w = 1.0;
    ASSERT_TRUE(transformer.getBuffer().setTransform(msg, "test"));
  }

  // Process callbacks until the condition is met. Returns false if this takes
  // more than 5 seconds.
  template <typename ConditionT>
  bool spinUntil(ConditionT condition) {
    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (!condition()) {
      if (deadline < std::chrono::steady_clock::now()) {
        return false;
      }
      executor_.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return true;
  }

 private:
  rclcpp::executors::SingleThreadedExecutor executor_;
};
}  // namespace wavemap

#endif  // WAVEMAP_ROS_TEST_ROS_TEST_BASE_H_
