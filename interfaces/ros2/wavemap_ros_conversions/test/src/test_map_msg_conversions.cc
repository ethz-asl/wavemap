#include <functional>
#include <memory>
#include <string>
#include <type_traits>
#include <vector>

#include <gtest/gtest.h>
#include <wavemap/core/common.h>
#include <wavemap/core/indexing/index_conversions.h>
#include <wavemap/core/map/hashed_blocks.h>
#include <wavemap/core/map/hashed_chunked_wavelet_octree.h>
#include <wavemap/core/map/hashed_wavelet_octree.h>
#include <wavemap/core/map/map_base.h>
#include <wavemap/core/utils/iterate/grid_iterator.h>
#include <wavemap/core/utils/print/eigen.h>
#include <wavemap/core/utils/thread_pool.h>
#include <wavemap/test/config_generator.h>
#include <wavemap/test/fixture_base.h>
#include <wavemap/test/geometry_generator.h>
#include <wavemap_msgs/msg/map.hpp>

#include "wavemap_ros_conversions/map_msg_conversions.h"

namespace wavemap {
template <typename MapT>
class MapMsgConversionsTest : public FixtureBase,
                              public GeometryGenerator,
                              public ConfigGenerator {
 protected:
  // NOTE: Chunked octrees are received as regular hashed octrees.
  using ReceivedMapT =
      std::conditional_t<std::is_same_v<MapT, HashedChunkedWaveletOctree>,
                         HashedWaveletOctree, MapT>;

  static wavemap_msgs::msg::Map toMsg(const MapBase& map) {
    wavemap_msgs::msg::Map map_msg;
    EXPECT_TRUE(convert::mapToRosMsg(map, "odom",
                                     builtin_interfaces::msg::Time{}, map_msg));
    return map_msg;
  }

  static typename ReceivedMapT::Ptr roundTrip(const MapBase& map) {
    MapBase::Ptr received_map;
    EXPECT_TRUE(convert::rosMsgToMap(toMsg(map), received_map));
    return std::dynamic_pointer_cast<ReceivedMapT>(received_map);
  }
};

using MapTypes = ::testing::Types<HashedBlocks, HashedWaveletOctree,
                                  HashedChunkedWaveletOctree>;
TYPED_TEST_SUITE(MapMsgConversionsTest, MapTypes, );

TYPED_TEST(MapMsgConversionsTest, PreserveHeaderAndMapSettings) {
  const auto config =
      ConfigGenerator::getRandomConfig<typename TypeParam::Config>();
  const TypeParam map(config);

  builtin_interfaces::msg::Time stamp;
  stamp.sec = 12;
  stamp.nanosec = 34;
  wavemap_msgs::msg::Map map_msg;
  ASSERT_TRUE(convert::mapToRosMsg(map, "odom", stamp, map_msg));
  EXPECT_EQ(map_msg.header.frame_id, "odom");
  EXPECT_EQ(map_msg.header.stamp, stamp);

  const auto received_map = TestFixture::roundTrip(map);
  ASSERT_TRUE(received_map);
  EXPECT_EQ(received_map->getMinCellWidth(), config.min_cell_width);
  EXPECT_EQ(received_map->getMinLogOdds(), config.min_log_odds);
  EXPECT_EQ(received_map->getMaxLogOdds(), config.max_log_odds);
  if constexpr (!std::is_same_v<TypeParam, HashedBlocks>) {
    EXPECT_EQ(received_map->getTreeHeight(), config.tree_height);
  }
}

TYPED_TEST(MapMsgConversionsTest, PreserveCellValues) {
  constexpr int kNumRepetitions = 3;
  for (int i = 0; i < kNumRepetitions; ++i) {
    TypeParam map(
        ConfigGenerator::getRandomConfig<typename TypeParam::Config>());
    const std::vector<Index3D> random_indices =
        GeometryGenerator::getRandomIndexVector<3>(
            1000u, 2000u, Index3D::Constant(-5000), Index3D::Constant(5000));
    for (const Index3D& index : random_indices) {
      map.addToCellValue(index, TestFixture::getRandomUpdate());
    }
    map.prune();

    const auto received_map = TestFixture::roundTrip(map);
    ASSERT_TRUE(received_map);

    // Both maps should have exactly the same leaves, in any order
    size_t num_leaves = 0;
    map.forEachLeaf([&](const OctreeIndex& node_index, FloatingPoint value) {
      ++num_leaves;
      const Index3D cell_index = convert::nodeIndexToMinCornerIndex(node_index);
      EXPECT_NEAR(received_map->getCellValue(cell_index), value, 1e-4f)
          << "At cell index " << print::eigen::oneLine(cell_index);
    });
    EXPECT_GT(num_leaves, 0u);
    received_map->forEachLeaf(
        [&num_leaves](const OctreeIndex&, FloatingPoint) { --num_leaves; });
    EXPECT_EQ(num_leaves, 0u);
  }
}

TYPED_TEST(MapMsgConversionsTest, PreserveObstacleSurroundedByFreeSpace) {
  // Create an occupied cell in a large, saturated region of free space
  const typename TypeParam::Config config{};
  const Index3D obstacle{10, 10, 10};
  TypeParam map(config);
  for (const Index3D& index : Grid<3>(Index3D::Zero(), Index3D::Constant(63))) {
    map.addToCellValue(
        index, index == obstacle ? config.max_log_odds : config.min_log_odds);
  }

  const auto received_map = TestFixture::roundTrip(map);
  ASSERT_TRUE(received_map);
  EXPECT_NEAR(received_map->getCellValue(obstacle), config.max_log_odds, 1e-3f);
}

TYPED_TEST(MapMsgConversionsTest, RemoveBlocksThatAreNoLongerInTheMap) {
  const typename TypeParam::Config config{};
  const Index3D old_cell{0, 0, 0};
  const Index3D new_cell{100, 100, 100};
  TypeParam old_map(config);
  old_map.addToCellValue(old_cell, 1.f);
  TypeParam new_map(config);
  new_map.addToCellValue(new_cell, 1.f);

  // Receive both maps, one after the other
  MapBase::Ptr received_map;
  ASSERT_TRUE(convert::rosMsgToMap(TestFixture::toMsg(old_map), received_map));
  const MapBase::Ptr first_received_map = received_map;
  ASSERT_TRUE(convert::rosMsgToMap(TestFixture::toMsg(new_map), received_map));

  EXPECT_EQ(received_map, first_received_map);
  EXPECT_NEAR(received_map->getCellValue(old_cell), 0.f, 1e-3f);
  EXPECT_NEAR(received_map->getCellValue(new_cell), 1.f, 1e-3f);
}

TYPED_TEST(MapMsgConversionsTest, RejectInvalidMapSettings) {
  const TypeParam map(typename TypeParam::Config{});
  auto map_msg = TestFixture::toMsg(map);
  for (auto& msg : map_msg.hashed_blocks) {
    msg.min_cell_width = -1.f;
  }
  for (auto& msg : map_msg.hashed_wavelet_octree) {
    msg.min_cell_width = -1.f;
  }

  MapBase::Ptr received_map;
  EXPECT_FALSE(convert::rosMsgToMap(map_msg, received_map));
  EXPECT_FALSE(received_map);
}

template <typename MapT>
class HashedOctreeMsgConversionsTest : public ::testing::Test {};

using HashedOctreeTypes =
    ::testing::Types<HashedWaveletOctree, HashedChunkedWaveletOctree>;
TYPED_TEST_SUITE(HashedOctreeMsgConversionsTest, HashedOctreeTypes, );

TYPED_TEST(HashedOctreeMsgConversionsTest, OnlyUpdateIncludedBlocks) {
  TypeParam map(typename TypeParam::Config{});
  const Index3D first_cell{0, 0, 0};
  const Index3D second_cell{-1, -1, -1};
  map.addToCellValue(first_cell, 1.f);
  map.addToCellValue(second_cell, 1.f);
  HashedWaveletOctree::Ptr received_map;
  wavemap_msgs::msg::HashedWaveletOctree first_msg;
  convert::mapToRosMsg(map, first_msg);
  ASSERT_TRUE(convert::rosMsgToMap(first_msg, received_map));

  // Change both blocks but only send the first, and request a missing block
  map.addToCellValue(first_cell, 1.f);
  map.addToCellValue(second_cell, 1.f);
  const std::vector<Index3D> include_blocks{{0, 0, 0}, {5, 5, 5}};
  wavemap_msgs::msg::HashedWaveletOctree second_msg;
  convert::mapToRosMsg(map, second_msg, include_blocks);
  ASSERT_EQ(second_msg.blocks.size(), 1u);
  ASSERT_TRUE(convert::rosMsgToMap(second_msg, received_map));

  EXPECT_NEAR(received_map->getCellValue(first_cell), 2.f, 1e-3f);
  EXPECT_NEAR(received_map->getCellValue(second_cell), 1.f, 1e-3f);
}

TYPED_TEST(HashedOctreeMsgConversionsTest, ThreadPoolDoesNotChangeMessage) {
  TypeParam map(typename TypeParam::Config{});
  for (int i = 0; i < 100; ++i) {
    map.addToCellValue(Index3D::Constant(200 * i), 0.1f * i);
  }

  wavemap_msgs::msg::HashedWaveletOctree expected_msg;
  convert::mapToRosMsg(map, expected_msg);
  ASSERT_EQ(expected_msg.blocks.size(), 100u);
  wavemap_msgs::msg::HashedWaveletOctree msg;
  convert::mapToRosMsg(map, msg, std::nullopt, std::make_shared<ThreadPool>(4));
  EXPECT_EQ(msg, expected_msg);
}

class MalformedMapMsgTest : public ::testing::Test {
 protected:
  const Index3D kMalformedBlockCell{0, 0, 0};
  const Index3D kValidBlockCell{-1, -1, -1};

  // Create a map message with two blocks, one of which will be malformed
  template <typename MapT>
  wavemap_msgs::msg::Map createMapMsg() {
    MapT map(typename MapT::Config{});
    map.addToCellValue(kMalformedBlockCell, 1.f);
    map.addToCellValue(kValidBlockCell, 1.f);
    wavemap_msgs::msg::Map map_msg;
    EXPECT_TRUE(convert::mapToRosMsg(map, "odom",
                                     builtin_interfaces::msg::Time{}, map_msg));
    return map_msg;
  }

  // Check that only the malformed block is dropped, including its old contents
  template <typename MapT>
  void expectOnlyMalformedBlockDropped(const wavemap_msgs::msg::Map& map_msg) {
    auto map = std::make_shared<MapT>(typename MapT::Config{});
    map->addToCellValue(kMalformedBlockCell, 1.f);
    MapBase::Ptr map_base = map;
    EXPECT_FALSE(convert::rosMsgToMap(map_msg, map_base));
    ASSERT_TRUE(map_base);
    EXPECT_NEAR(map_base->getCellValue(kMalformedBlockCell), 0.f, 1e-3f);
    EXPECT_NEAR(map_base->getCellValue(kValidBlockCell), 1.f, 1e-3f);
  }
};

TEST_F(MalformedMapMsgTest, HashedBlockWithWrongNumberOfValues) {
  const auto map_msg = createMapMsg<HashedBlocks>();
  for (const int size_change : {-1, 1}) {
    auto malformed_map_msg = map_msg;
    auto& blocks = malformed_map_msg.hashed_blocks.front().blocks;
    ASSERT_EQ(blocks.size(), 2u);
    for (auto& block : blocks) {
      if (block.block_index.x == 0) {
        block.values.resize(block.values.size() + size_change, 1.f);
      }
    }
    expectOnlyMalformedBlockDropped<HashedBlocks>(malformed_map_msg);
  }
}

TEST_F(MalformedMapMsgTest, HashedWaveletOctreeBlockWithMalformedNodes) {
  const auto map_msg = createMapMsg<HashedWaveletOctree>();
  using BlockMsg = wavemap_msgs::msg::HashedWaveletOctreeBlock;
  const auto resize_nodes = [](BlockMsg& block, int size_change) {
    const size_t num_nodes =
        block.allocated_children_bitsets.size() + size_change;
    block.allocated_children_bitsets.resize(num_nodes);
    block.detail_coefficients.resize(7 * num_nodes);
  };
  const std::vector<std::function<void(BlockMsg&)>> corruptions{
      // Missing or superfluous nodes
      [&](BlockMsg& block) {
        resize_nodes(block, -block.allocated_children_bitsets.size());
      },
      [&](BlockMsg& block) { resize_nodes(block, -1); },
      [&](BlockMsg& block) { resize_nodes(block, 1); },
      // Arrays with different numbers of nodes
      [](BlockMsg& block) { block.detail_coefficients.pop_back(); },
      [](BlockMsg& block) { block.allocated_children_bitsets.pop_back(); },
      // A child below the smallest cells of the map
      [&](BlockMsg& block) {
        block.allocated_children_bitsets.back() = 1;
        resize_nodes(block, 1);
      }};
  for (size_t i = 0; i < corruptions.size(); ++i) {
    SCOPED_TRACE("Corruption " + std::to_string(i));
    auto malformed_map_msg = map_msg;
    auto& blocks = malformed_map_msg.hashed_wavelet_octree.front().blocks;
    ASSERT_EQ(blocks.size(), 2u);
    for (auto& block : blocks) {
      if (block.block_index.x == 0) {
        corruptions[i](block);
      }
    }
    expectOnlyMalformedBlockDropped<HashedWaveletOctree>(malformed_map_msg);
  }
}

TEST_F(MalformedMapMsgTest, KeepExistingMapIfMessageDoesNotContainOneMap) {
  const MapBase::Ptr original_map =
      std::make_shared<HashedBlocks>(HashedBlocks::Config{});
  MapBase::Ptr map = original_map;

  wavemap_msgs::msg::Map map_msg;
  EXPECT_FALSE(convert::rosMsgToMap(map_msg, map));
  EXPECT_EQ(map, original_map);

  map_msg = createMapMsg<HashedBlocks>();
  map_msg.hashed_wavelet_octree.emplace_back();
  EXPECT_FALSE(convert::rosMsgToMap(map_msg, map));
  EXPECT_EQ(map, original_map);
}
}  // namespace wavemap
