#include <memory>
#include <string>

#include <gtest/gtest.h>

#include "wavemap/core/common.h"
#include "wavemap/core/integrator/integrator_base.h"
#include "wavemap/core/integrator/integrator_factory.h"
#include "wavemap/core/integrator/projection_model/projector_base.h"
#include "wavemap/core/map/map_factory.h"

namespace wavemap {
class IntegratorFactoryTest : public ::testing::Test {
 protected:
  // Try to create an integrator for a LiDAR with the given horizontal
  // resolution and field of view
  static std::unique_ptr<IntegratorBase> createLidarIntegrator(
      IntegratorType integrator_type, MapType map_type,
      ProjectorType projector_type, int num_columns,
      FloatingPoint fov_degrees) {
    const auto degrees = [](FloatingPoint value) {
      return param::Value{param::Map{{"degrees", param::Value{value}}}};
    };
    const auto meters = [](FloatingPoint value) {
      return param::Value{param::Map{{"meters", param::Value{value}}}};
    };

    const param::Value map_params{param::Map{{"min_cell_width", meters(0.1f)}}};
    const param::Value integrator_params{param::Map{
        {"projection_model",
         param::Value{param::Map{
             {"type", param::Value{projector_type.toStr()}},
             {"elevation",
              param::Value{param::Map{{"min_angle", degrees(-45.f)},
                                      {"max_angle", degrees(45.f)},
                                      {"num_cells", param::Value{64}}}}},
             {"azimuth", param::Value{param::Map{
                             {"min_angle", degrees(-fov_degrees / 2.f)},
                             {"max_angle", degrees(fov_degrees / 2.f)},
                             {"num_cells", param::Value{num_columns}}}}}}}},
        {"measurement_model",
         param::Value{
             param::Map{{"type", param::Value{std::string{"continuous_beam"}}},
                        {"angle_sigma", degrees(0.035f)},
                        {"range_sigma", meters(0.05f)}}}},
        {"integration_method",
         param::Value{param::Map{{"min_range", meters(1.f)},
                                 {"max_range", meters(15.f)}}}}}};

    return IntegratorFactory::create(integrator_type, integrator_params,
                                     MapFactory::create(map_type, map_params));
  }
};

// NOTE: Whether an image of exactly 360 degrees wraps around depends on how its
//       angles are rounded, so we use a slightly smaller field of view that
//       still leaves no gap between the first and last column.
constexpr FloatingPoint kWrappingFoV = 359.8f;

TEST_F(IntegratorFactoryTest, CoarseToFineRejectsUnsupportedWrappingWidths) {
  struct Combination {
    IntegratorType::Id integrator_type;
    MapType::Id map_type;
  };
  for (const auto& [integrator_type, map_type] :
       {Combination{IntegratorType::kCoarseToFineIntegrator, MapType::kOctree},
        Combination{IntegratorType::kWaveletIntegrator,
                    MapType::kWaveletOctree},
        Combination{IntegratorType::kHashedWaveletIntegrator,
                    MapType::kHashedWaveletOctree},
        Combination{IntegratorType::kHashedChunkedWaveletIntegrator,
                    MapType::kHashedChunkedWaveletOctree}}) {
    for (const auto projector_type : {ProjectorType::kSphericalProjector,
                                      ProjectorType::kOusterProjector}) {
      SCOPED_TRACE(IntegratorType::toStr(integrator_type) + " with " +
                   ProjectorType::toStr(projector_type));
      const auto create = [&, integrator_type = integrator_type,
                           map_type = map_type](int num_columns,
                                                FloatingPoint fov_degrees) {
        return createLidarIntegrator(integrator_type, map_type, projector_type,
                                     num_columns, fov_degrees);
      };
      EXPECT_EQ(create(1000, kWrappingFoV), nullptr);
      EXPECT_NE(create(1024, kWrappingFoV), nullptr);
      // Images that don't wrap around can have any width
      EXPECT_NE(create(1000, 180.f), nullptr);
    }
  }
}

TEST_F(IntegratorFactoryTest, FixedResolutionAcceptsAnyWrappingWidth) {
  for (const int num_columns : {1000, 1024}) {
    EXPECT_NE(createLidarIntegrator(IntegratorType::kFixedResolutionIntegrator,
                                    MapType::kHashedBlocks,
                                    ProjectorType::kSphericalProjector,
                                    num_columns, kWrappingFoV),
              nullptr);
  }
}
}  // namespace wavemap
