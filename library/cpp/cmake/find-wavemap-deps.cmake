if (CMAKE_VERSION VERSION_GREATER_EQUAL 3.24)
  # Give files from FetchContent the time of extraction, such that the targets
  # that depend on them are rebuilt when the URL changes
  cmake_policy(SET CMP0135 NEW)
endif ()

# Eigen
if (USE_SYSTEM_EIGEN)
  find_package(Eigen3 QUIET NO_MODULE)
endif ()
if (USE_SYSTEM_EIGEN AND TARGET Eigen3::Eigen)
  message(STATUS "Using system Eigen (version ${Eigen3_VERSION})")
else ()
  message(STATUS "Fetching external Eigen")
  set(USE_SYSTEM_EIGEN OFF)
  include("${CMAKE_CURRENT_LIST_DIR}/eigen/eigen.cmake")
endif ()

# Threads
set(THREADS_PREFER_PTHREAD_FLAG ON)
find_package(Threads REQUIRED)

# Optional dependencies
find_package(tracy QUIET)
