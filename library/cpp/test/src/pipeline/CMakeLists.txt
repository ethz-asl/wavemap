add_executable(test_wavemap_pipeline)

target_include_directories(test_wavemap_pipeline
                           PRIVATE ${PROJECT_SOURCE_DIR}/test/include)
target_sources(test_wavemap_pipeline PRIVATE test_pipeline.cc)

set_wavemap_target_properties(test_wavemap_pipeline)
target_link_libraries(test_wavemap_pipeline wavemap_core wavemap_pipeline
                      GTest::gtest_main)

gtest_discover_tests(test_wavemap_pipeline)
