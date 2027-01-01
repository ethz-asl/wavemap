#include <gtest/gtest.h>
#include <ros/ros.h>

// NOTE: The tests need a running ROS master, which rostest provides.
int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  ros::init(argc, argv, "test_wavemap_ros");
  const ros::NodeHandle nh;  // Keeps the node alive between tests
  return RUN_ALL_TESTS();
}
