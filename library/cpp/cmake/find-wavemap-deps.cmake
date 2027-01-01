if (CMAKE_VERSION VERSION_GREATER 3.24)
  cmake_policy(SET CMP0135 OLD)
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

# GLOG
if (USE_SYSTEM_GLOG)
  find_package(glog QUIET)
  if (NOT glog_FOUND)
    find_package(PkgConfig QUIET)
    if (PkgConfig_FOUND)
      pkg_check_modules(glog QUIET libglog)
    endif ()
  endif ()
endif ()
if (USE_SYSTEM_GLOG AND glog_FOUND)
  message(STATUS "Using system Glog (version ${glog_VERSION})")
else ()
  message(STATUS "Fetching external Glog")
  set(USE_SYSTEM_GLOG OFF)
  include("${CMAKE_CURRENT_LIST_DIR}/glog/glog.cmake")
endif ()

# Threads
set(THREADS_PREFER_PTHREAD_FLAG ON)
find_package(Threads REQUIRED)

# Optional dependencies
find_package(tracy QUIET)
