cmake_minimum_required(VERSION 3.22)
project(wavemap_rviz_plugin)

# Find dependencies
# NOTE: rviz_common also finds Qt, in the version that Rviz was built with.
find_package(ament_cmake REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rviz_common REQUIRED)
find_package(rviz_ogre_vendor REQUIRED)
find_package(std_srvs REQUIRED)
find_package(wavemap REQUIRED)
find_package(wavemap_msgs REQUIRED)
find_package(wavemap_ros_conversions REQUIRED)

# Libraries
# NOTE: The headers that contain Q_OBJECT classes are listed as sources, such
#       that CMake runs Qt's meta-object compiler on them.
set(CMAKE_AUTOMOC ON)
add_library(
  ${PROJECT_NAME} SHARED
  include/wavemap_rviz_plugin/utils/button_property.h
  include/wavemap_rviz_plugin/visuals/cell_selector.h
  include/wavemap_rviz_plugin/visuals/slice_visual.h
  include/wavemap_rviz_plugin/visuals/voxel_visual.h
  include/wavemap_rviz_plugin/wavemap_map_display.h
  src/utils/button_property.cc
  src/utils/cell_drawing.cc
  src/utils/color_conversions.cc
  src/visuals/cell_selector.cc
  src/visuals/slice_visual.cc
  src/visuals/voxel_visual.cc
  src/wavemap_map_display.cc)
set_wavemap_target_properties(${PROJECT_NAME})
target_include_directories(${PROJECT_NAME} PUBLIC ${PROJECT_SOURCE_DIR}/include)
target_link_libraries(
  ${PROJECT_NAME}
  PUBLIC wavemap::wavemap_core
         wavemap::wavemap_io
         wavemap_ros_conversions::wavemap_ros_conversions
         pluginlib::pluginlib
         rclcpp::rclcpp
         rviz_common::rviz_common
         rviz_ogre_vendor::OgreMain
         ${std_srvs_TARGETS}
         ${wavemap_msgs_TARGETS})
# Keep Qt from defining "emit", "slots", etc. as macros
target_compile_definitions(${PROJECT_NAME} PUBLIC QT_NO_KEYWORDS)
pluginlib_export_plugin_description_file(rviz_common plugin_description.xml)

# Tests
if (BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(
    test_${PROJECT_NAME} test/src/main.cc test/src/test_button_property.cc
    test/src/test_cell_selector.cc test/src/test_wavemap_map_display.cc)
  set_wavemap_target_properties(test_${PROJECT_NAME})
  target_link_libraries(test_${PROJECT_NAME} ${PROJECT_NAME})
endif ()

# Support installs
install(TARGETS ${PROJECT_NAME} LIBRARY DESTINATION lib)
install(DIRECTORY icons DESTINATION share/${PROJECT_NAME})

# Register ament package
ament_package()
