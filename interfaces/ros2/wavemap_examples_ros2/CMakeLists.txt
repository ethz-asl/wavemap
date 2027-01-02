cmake_minimum_required(VERSION 3.22)
project(wavemap_examples_ros2)

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(wavemap REQUIRED)
find_package(wavemap_msgs REQUIRED)
find_package(wavemap_ros_conversions REQUIRED)

# Add each set of examples
add_subdirectory(io)

# Register ament package
ament_package()
