cmake_minimum_required(VERSION 3.22)
project(wavemap LANGUAGES CXX)

# Default to an optimized build
if (NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif ()

# Load the library, which also installs its own CMake config
add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../../../library/cpp
                 ${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME})
