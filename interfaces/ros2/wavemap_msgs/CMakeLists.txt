cmake_minimum_required(VERSION 3.22)
project(wavemap_msgs)

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

# Generate the messages and services
rosidl_generate_interfaces(
  ${PROJECT_NAME}
  msg/HashedBlock.msg
  msg/HashedBlocks.msg
  msg/HashedWaveletOctree.msg
  msg/HashedWaveletOctreeBlock.msg
  msg/Index3D.msg
  msg/Map.msg
  srv/FilePath.srv
  DEPENDENCIES
  std_msgs)

# Register ament package
ament_export_dependencies(rosidl_default_runtime)
ament_package()
