#include <chrono>
#include <optional>

#include <gtest/gtest.h>

#include "wavemap/core/map/hashed_chunked_wavelet_octree.h"
#include "wavemap/core/map/hashed_wavelet_octree.h"
#include "wavemap/core/utils/time/map_time.h"

namespace wavemap {
class MapTimeTest : public ::testing::Test {
 protected:
  void TearDown() override { setMapTime(std::nullopt); }
};

TEST_F(MapTimeTest, UseCurrentTimeUnlessSet) {
  const Timestamp recorded_time{std::chrono::hours(1)};
  setMapTime(recorded_time);
  EXPECT_EQ(getMapTime(), recorded_time);

  setMapTime(std::nullopt);
  const Timestamp start_time = Time::now();
  const Timestamp map_time = getMapTime();
  EXPECT_LE(start_time, map_time);
  EXPECT_LE(map_time, Time::now());
}

template <typename MapT>
class MapTimeTypedTest : public MapTimeTest {};
using MapTypes =
    ::testing::Types<HashedWaveletOctree, HashedChunkedWaveletOctree>;
TYPED_TEST_SUITE(MapTimeTypedTest, MapTypes, );

TYPED_TEST(MapTimeTypedTest, StampBlocksWithMapTime) {
  const Timestamp update_time{std::chrono::hours(1)};
  setMapTime(update_time);
  TypeParam map{typename TypeParam::Config{}};
  map.addToCellValue({1, 2, 3}, 1.f);

  setMapTime(update_time + std::chrono::seconds(3));
  int num_blocks = 0;
  map.forEachBlock([&](const Index3D& /*block_index*/, const auto& block) {
    EXPECT_EQ(block.getLastUpdatedStamp(), update_time);
    EXPECT_FLOAT_EQ(block.getTimeSinceLastUpdated(), 3.f);
    ++num_blocks;
  });
  EXPECT_EQ(num_blocks, 1);
}
}  // namespace wavemap
