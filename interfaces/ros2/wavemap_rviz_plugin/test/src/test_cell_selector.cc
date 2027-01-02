#include <memory>

#include <gtest/gtest.h>
#include <rviz_common/properties/property.hpp>
#include <wavemap/core/indexing/index_conversions.h>
#include <wavemap/core/map/hashed_blocks.h>
#include <wavemap/core/map/hashed_wavelet_octree.h>
#include <wavemap/core/utils/iterate/grid_iterator.h>

#include "wavemap_rviz_plugin/visuals/cell_selector.h"

namespace wavemap::rviz_plugin {
class CellSelectorTest : public ::testing::Test {
 protected:
  // Create a map with an occupied cube of 3x3x3 cells, whose sides along the
  // negative x-axis are next to free space. All other cells are unknown.
  template <typename MapT>
  std::shared_ptr<MapT> createMap() {
    auto map = std::make_shared<MapT>(typename MapT::Config{});
    for (const auto& index : Grid<3>(Index3D{-1, -1, -1}, Index3D{1, 1, 1})) {
      map->addToCellValue(index, 1.f);
    }
    for (const auto& index : Grid<3>(Index3D{-2, -2, -2}, Index3D{-2, 2, 2})) {
      map->addToCellValue(index, -1.f);
    }
    return map;
  }

  bool shouldBeDrawn(const MapBase& map, const Index3D& index) {
    return selector_.shouldBeDrawn(OctreeIndex{0, index},
                                   map.getCellValue(index));
  }

  void setProperty(const char* name, float value) {
    ASSERT_TRUE(root_.subProp(name)->setValue(value));
  }

  rviz_common::properties::Property root_;
  int num_redraws_ = 0;
  CellSelector selector_{&root_, [this] { ++num_redraws_; }};

  const Index3D free_cell_{-2, 0, 0};
  const Index3D surface_cell_{-1, 0, 0};
  const Index3D enclosed_cell_{0, 0, 0};
  const Index3D cell_next_to_unknown_{1, 0, 0};
  const Index3D unknown_cell_{5, 0, 0};
};

TEST_F(CellSelectorTest, SurfaceModeDrawsOccupiedCellsNextToFreeSpace) {
  const auto map = createMap<HashedWaveletOctree>();
  selector_.setMap(map);
  EXPECT_TRUE(shouldBeDrawn(*map, surface_cell_));
  EXPECT_FALSE(shouldBeDrawn(*map, free_cell_));
  EXPECT_FALSE(shouldBeDrawn(*map, enclosed_cell_));
  EXPECT_FALSE(shouldBeDrawn(*map, cell_next_to_unknown_));
  EXPECT_FALSE(shouldBeDrawn(*map, unknown_cell_));
}

TEST_F(CellSelectorTest, SurfaceModeDrawsAllOccupiedCellsOfOtherMapTypes) {
  const auto map = createMap<HashedBlocks>();
  selector_.setMap(map);
  EXPECT_TRUE(shouldBeDrawn(*map, surface_cell_));
  EXPECT_TRUE(shouldBeDrawn(*map, enclosed_cell_));
  EXPECT_TRUE(shouldBeDrawn(*map, cell_next_to_unknown_));
  EXPECT_FALSE(shouldBeDrawn(*map, free_cell_));
  EXPECT_FALSE(shouldBeDrawn(*map, unknown_cell_));
}

TEST_F(CellSelectorTest, BandModeDrawsKnownCellsBetweenThresholds) {
  const auto map = createMap<HashedWaveletOctree>();
  selector_.setMap(map);
  ASSERT_TRUE(root_.subProp("Cell selector")->setValue("Band"));
  setProperty("Min log odds", -2.f);
  setProperty("Max log odds", 0.5f);
  EXPECT_TRUE(shouldBeDrawn(*map, free_cell_));
  EXPECT_FALSE(shouldBeDrawn(*map, enclosed_cell_));
  EXPECT_FALSE(shouldBeDrawn(*map, unknown_cell_));
  setProperty("Max log odds", 2.f);
  EXPECT_TRUE(shouldBeDrawn(*map, enclosed_cell_));
  EXPECT_EQ(num_redraws_, 4);
}

TEST_F(CellSelectorTest, UseNewValuesAfterMapChanges) {
  const auto map = createMap<HashedWaveletOctree>();
  selector_.setMap(map);
  ASSERT_FALSE(shouldBeDrawn(*map, cell_next_to_unknown_));
  map->addToCellValue(Index3D{2, 0, 0}, -1.f);
  // Also add a distant cell, such that new blocks have to be allocated
  map->addToCellValue(Index3D{1000, 0, 0}, 1.f);
  map->addToCellValue(Index3D{1001, 0, 0}, -1.f);
  selector_.setMap(map);
  EXPECT_TRUE(shouldBeDrawn(*map, cell_next_to_unknown_));
  EXPECT_TRUE(shouldBeDrawn(*map, Index3D{1000, 0, 0}));
}
}  // namespace wavemap::rviz_plugin
