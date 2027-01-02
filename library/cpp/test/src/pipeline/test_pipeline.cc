#include <chrono>
#include <memory>
#include <optional>
#include <string>

#include <gtest/gtest.h>

#include "wavemap/core/common.h"
#include "wavemap/core/data_structure/pointcloud.h"
#include "wavemap/core/map/hashed_wavelet_octree.h"
#include "wavemap/core/utils/time/map_time.h"
#include "wavemap/pipeline/map_operations/threshold_map_operation.h"
#include "wavemap/pipeline/pipeline.h"

namespace wavemap {
TEST(PipelineTest, OnlyUpdateNewMapAfterSetMap) {
  const param::Map integration_method{
      {"type", param::Value{std::string{"ray_tracing_integrator"}}}};
  const param::Value integrator_params{
      param::Map{{"integration_method", param::Value{integration_method}}}};
  const auto previous_map =
      std::make_shared<HashedWaveletOctree>(HashedWaveletOctreeConfig{});
  const auto new_map =
      std::make_shared<HashedWaveletOctree>(HashedWaveletOctreeConfig{});

  Pipeline pipeline(previous_map);
  ASSERT_TRUE(pipeline.addIntegrator("integrator", integrator_params));

  // Integrators that refer to the previous map get removed
  pipeline.setMap(new_map);
  EXPECT_FALSE(pipeline.hasIntegrator("integrator"));

  // Integrators that are added afterward update the new map
  ASSERT_TRUE(pipeline.addIntegrator("integrator", integrator_params));
  PosedPointcloud<> pointcloud(Transformation3D{});
  pointcloud.resize(1);
  pointcloud[0] = Point3D{2.f, 0.f, 0.f};
  ASSERT_TRUE(pipeline.runPipeline({"integrator"}, pointcloud));
  EXPECT_TRUE(previous_map->empty());
  EXPECT_FALSE(new_map->empty());
}

TEST(PipelineTest, ApplyOperationsToNewMapAfterSetMap) {
  const Index3D cell_index{1, 2, 3};
  const HashedWaveletOctreeConfig config;
  const FloatingPoint excessive_value = 2.f * config.max_log_odds;
  const auto previous_map = std::make_shared<HashedWaveletOctree>(config);
  const auto new_map = std::make_shared<HashedWaveletOctree>(config);
  previous_map->setCellValue(cell_index, excessive_value);
  new_map->setCellValue(cell_index, excessive_value);

  Pipeline pipeline(previous_map);
  ASSERT_TRUE(pipeline.addOperation(std::make_unique<ThresholdMapOperation>(
      ThresholdMapOperationConfig{}, previous_map)));
  pipeline.setMap(new_map);
  pipeline.runOperations(/*force_run_all=*/true);

  constexpr FloatingPoint kTolerance = 1e-3f;
  EXPECT_NEAR(new_map->getCellValue(cell_index), config.max_log_odds,
              kTolerance);
  EXPECT_NEAR(previous_map->getCellValue(cell_index), excessive_value,
              kTolerance);
}
TEST(PipelineTest, RateLimitOperationsWithMapTime) {
  const Index3D cell_index{1, 2, 3};
  const HashedWaveletOctreeConfig config;
  const auto map = std::make_shared<HashedWaveletOctree>(config);
  Pipeline pipeline(map);
  ThresholdMapOperationConfig operation_config;
  operation_config.once_every = 2.f;
  ASSERT_TRUE(pipeline.addOperation(
      std::make_unique<ThresholdMapOperation>(operation_config, map)));
  constexpr FloatingPoint kTolerance = 1e-3f;

  const Timestamp start_time{std::chrono::hours(1)};
  setMapTime(start_time);
  pipeline.runOperations();
  const FloatingPoint excessive_value = 2.f * config.max_log_odds;
  map->addToCellValue(cell_index, excessive_value);

  setMapTime(start_time + std::chrono::seconds(1));
  pipeline.runOperations();
  EXPECT_NEAR(map->getCellValue(cell_index), excessive_value, kTolerance);

  setMapTime(start_time + std::chrono::seconds(3));
  pipeline.runOperations();
  EXPECT_NEAR(map->getCellValue(cell_index), config.max_log_odds, kTolerance);

  setMapTime(std::nullopt);
}
}  // namespace wavemap
