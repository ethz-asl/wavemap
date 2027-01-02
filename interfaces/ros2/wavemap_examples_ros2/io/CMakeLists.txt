# Binaries
add_executable(receive_map_over_ros receive_map_over_ros.cc)
set_wavemap_target_properties(receive_map_over_ros)
target_link_libraries(
  receive_map_over_ros PUBLIC rclcpp::rclcpp
                              wavemap_ros_conversions::wavemap_ros_conversions)

add_executable(send_map_over_ros send_map_over_ros.cc)
set_wavemap_target_properties(send_map_over_ros)
target_link_libraries(
  send_map_over_ros PUBLIC rclcpp::rclcpp
                           wavemap_ros_conversions::wavemap_ros_conversions)

# Support installs
install(TARGETS receive_map_over_ros send_map_over_ros
        DESTINATION lib/${PROJECT_NAME})
