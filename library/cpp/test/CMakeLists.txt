find_package(GTest REQUIRED)
include(GoogleTest)
enable_testing()

add_subdirectory(src/core)
add_subdirectory(src/io)
add_subdirectory(src/pipeline)
