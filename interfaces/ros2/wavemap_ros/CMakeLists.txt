cmake_minimum_required(VERSION 3.22)
project(wavemap_ros)

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(image_transport REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(rosbag2_storage REQUIRED)
find_package(rosbag2_transport REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(wavemap REQUIRED)
find_package(wavemap_msgs REQUIRED)
find_package(wavemap_ros_conversions REQUIRED)

# Optional dependencies
find_package(livox_ros_driver2 QUIET)

# Libraries
add_library(
  ${PROJECT_NAME} SHARED
  src/inputs/depth_image_topic_input.cc
  src/inputs/pointcloud_topic_input.cc
  src/inputs/ros_input_base.cc
  src/inputs/ros_input_factory.cc
  src/map_operations/crop_map_operation.cc
  src/map_operations/map_ros_operation_factory.cc
  src/map_operations/publish_map_operation.cc
  src/map_operations/publish_pointcloud_operation.cc
  src/ros_server.cc
  src/utils/bag_processing.cc
  src/utils/pointcloud_undistortion.cc
  src/utils/ros_log_sink.cc
  src/utils/tf_transformer.cc)
set_wavemap_target_properties(${PROJECT_NAME})
target_include_directories(
  ${PROJECT_NAME} PUBLIC $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
                         $<INSTALL_INTERFACE:include>)
target_link_libraries(
  ${PROJECT_NAME}
  PUBLIC wavemap::wavemap_core
         wavemap::wavemap_io
         wavemap::wavemap_pipeline
         wavemap_ros_conversions::wavemap_ros_conversions
         image_transport::image_transport
         rclcpp::rclcpp
         tf2::tf2
         tf2_ros::tf2_ros
         ${sensor_msgs_TARGETS}
         ${std_srvs_TARGETS}
         ${wavemap_msgs_TARGETS}
  PRIVATE rosbag2_cpp::rosbag2_cpp rosbag2_storage::rosbag2_storage
          rosbag2_transport::rosbag2_transport ${tf2_msgs_TARGETS})
if (livox_ros_driver2_FOUND)
  message(STATUS "Found livox_ros_driver2. Enabling support for Livox LiDARs.")
  target_compile_definitions(${PROJECT_NAME} PRIVATE LIVOX_AVAILABLE)
  target_link_libraries(${PROJECT_NAME} PRIVATE ${livox_ros_driver2_TARGETS})
else ()
  message(STATUS "Could not find livox_ros_driver2. "
                 "Building without support for Livox LiDARs.")
endif ()

# Binaries
add_executable(ros_server app/ros_server.cc)
set_wavemap_target_properties(ros_server)
target_link_libraries(ros_server ${PROJECT_NAME})
add_executable(bag_processor app/bag_processor.cc)
set_wavemap_target_properties(bag_processor)
target_link_libraries(bag_processor ${PROJECT_NAME})

# Tests
if (BUILD_TESTING)
  find_package(ament_cmake_ros REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  ament_add_ros_isolated_gtest(
    test_${PROJECT_NAME} test/src/test_bag_processing.cc
    test/src/test_map_operations.cc test/src/test_pointcloud_undistortion.cc
    test/src/test_ros_inputs.cc test/src/test_ros_server.cc TIMEOUT 120)
  set_wavemap_target_properties(test_${PROJECT_NAME})
  target_include_directories(test_${PROJECT_NAME}
                             PRIVATE ${PROJECT_SOURCE_DIR}/test/include)
  target_compile_definitions(test_${PROJECT_NAME}
                             PRIVATE CONFIG_DIR="${PROJECT_SOURCE_DIR}/config")
  if (livox_ros_driver2_FOUND)
    target_compile_definitions(test_${PROJECT_NAME} PRIVATE LIVOX_AVAILABLE)
  endif ()
  target_link_libraries(
    test_${PROJECT_NAME} ${PROJECT_NAME} rosbag2_cpp::rosbag2_cpp
    rosbag2_transport::rosbag2_transport ${tf2_msgs_TARGETS})
  add_launch_test(test/launch/test_wavemap_server.py TIMEOUT 120)
endif ()

# Support installs
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME}
        LIBRARY DESTINATION lib)
install(TARGETS bag_processor ros_server
        RUNTIME DESTINATION lib/${PROJECT_NAME})
install(
  DIRECTORY include/${PROJECT_NAME}
  DESTINATION include
  FILES_MATCHING
  PATTERN "*.h")
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

# Register ament package
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(
  image_transport
  rclcpp
  sensor_msgs
  std_srvs
  tf2
  tf2_ros
  wavemap
  wavemap_msgs
  wavemap_ros_conversions)
ament_package()
