cmake_minimum_required(VERSION 3.22)
project(wavemap_ros_conversions)

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(wavemap REQUIRED)
find_package(wavemap_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)

# Libraries
add_library(
  ${PROJECT_NAME} SHARED src/config_conversions.cc src/map_msg_conversions.cc
                         src/sensor_msg_conversions.cc)
set_wavemap_target_properties(${PROJECT_NAME})
target_include_directories(
  ${PROJECT_NAME} PUBLIC $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
                         $<INSTALL_INTERFACE:include>)
target_link_libraries(
  ${PROJECT_NAME}
  PUBLIC wavemap::wavemap_core ${builtin_interfaces_TARGETS}
         ${geometry_msgs_TARGETS} ${sensor_msgs_TARGETS} ${wavemap_msgs_TARGETS}
  PRIVATE yaml-cpp::yaml-cpp)

# Tests
if (BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(
    test_${PROJECT_NAME} test/src/test_config_conversions.cc
    test/src/test_map_msg_conversions.cc
    test/src/test_sensor_msg_conversions.cc)
  set_wavemap_target_properties(test_${PROJECT_NAME})
  target_include_directories(
    test_${PROJECT_NAME}
    PRIVATE ${PROJECT_SOURCE_DIR}/../../../library/cpp/test/include)
  target_link_libraries(test_${PROJECT_NAME} ${PROJECT_NAME})
endif ()

# Support installs
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME}
        LIBRARY DESTINATION lib)
install(
  DIRECTORY include/${PROJECT_NAME}
  DESTINATION include
  FILES_MATCHING
  PATTERN "*.h")

# Register ament package
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(builtin_interfaces geometry_msgs sensor_msgs wavemap
                          wavemap_msgs)
ament_package()
