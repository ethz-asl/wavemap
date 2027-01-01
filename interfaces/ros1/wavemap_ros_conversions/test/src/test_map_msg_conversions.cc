#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <wavemap/core/common.h>
#include <wavemap/core/map/hashed_blocks.h>
#include <wavemap/core/map/hashed_chunked_wavelet_octree.h>
#include <wavemap/core/map/hashed_wavelet_octree.h>
#include <wavemap/core/map/map_base.h>
#include <wavemap/test/config_generator.h>
#include <wavemap/test/fixture_base.h>
#include <wavemap/test/geometry_generator.h>
#include <wavemap_msgs/Map.h>

#include "wavemap_ros_conversions/map_msg_conversions.h"

namespace wavemap {
template <typename MapType>
class MapMsgConversionsTest : public FixtureBase,
                              public GeometryGenerator,
                              public ConfigGenerator {
 protected:
  void SetUp() override {
    ros::Time::init();
    stamp = ros::Time::now();
  }

  const std::string frame_id = "odom";
  ros::Time stamp{};
  static constexpr FloatingPoint kAcceptableReconstructionError = 5e-2f;
};

using MapTypes = ::testing::Types<HashedBlocks, HashedWaveletOctree,
                                  HashedChunkedWaveletOctree>;
TYPED_TEST_SUITE(MapMsgConversionsTest, MapTypes, );

TYPED_TEST(MapMsgConversionsTest, MetadataPreservation) {
  const auto config =
      ConfigGenerator::getRandomConfig<typename TypeParam::Config>();

  // Create the original map and make sure it matches the config
  typename TypeParam::ConstPtr map = std::make_shared<TypeParam>(config);
  ASSERT_EQ(map->getMinCellWidth(), config.min_cell_width);
  ASSERT_EQ(map->getMinLogOdds(), config.min_log_odds);
  ASSERT_EQ(map->getMaxLogOdds(), config.max_log_odds);
  if constexpr (!std::is_same_v<TypeParam, HashedBlocks>) {
    ASSERT_EQ(map->getTreeHeight(), config.tree_height);
  }

  // Convert to base pointer
  MapBase::ConstPtr map_base = map;
  ASSERT_EQ(map_base->getMinCellWidth(), config.min_cell_width);
  ASSERT_EQ(map_base->getMinLogOdds(), config.min_log_odds);
  ASSERT_EQ(map_base->getMaxLogOdds(), config.max_log_odds);

  // Serialize and deserialize
  wavemap_msgs::Map map_msg;
  ASSERT_TRUE(convert::mapToRosMsg(*map_base, TestFixture::frame_id,
                                   TestFixture::stamp, map_msg));
  MapBase::Ptr map_base_round_trip;
  ASSERT_TRUE(convert::rosMsgToMap(map_msg, map_base_round_trip));
  ASSERT_TRUE(map_base_round_trip);

  // Check the header
  EXPECT_EQ(map_msg.header.frame_id, TestFixture::frame_id);
  EXPECT_EQ(map_msg.header.stamp, TestFixture::stamp);

  // TODO(victorr): Add option to deserialize into hashed chunked wavelet
  //                octrees, instead of implicitly converting them to regular
  //                hashed wavelet octrees.
  if constexpr (std::is_same_v<TypeParam, HashedChunkedWaveletOctree>) {
    HashedWaveletOctree::ConstPtr map_round_trip =
        std::dynamic_pointer_cast<HashedWaveletOctree>(map_base_round_trip);
    ASSERT_TRUE(map_round_trip);

    // Check that the metadata still matches the original config
    EXPECT_EQ(map_round_trip->getMinCellWidth(), config.min_cell_width);
    EXPECT_EQ(map_round_trip->getMinLogOdds(), config.min_log_odds);
    EXPECT_EQ(map_round_trip->getMaxLogOdds(), config.max_log_odds);
    EXPECT_EQ(map_round_trip->getTreeHeight(), config.tree_height);
  } else {
    typename TypeParam::ConstPtr map_round_trip =
        std::dynamic_pointer_cast<TypeParam>(map_base_round_trip);
    ASSERT_TRUE(map_round_trip);

    // Check that the metadata still matches the original config
    EXPECT_EQ(map_round_trip->getMinCellWidth(), config.min_cell_width);
    EXPECT_EQ(map_round_trip->getMinLogOdds(), config.min_log_odds);
    EXPECT_EQ(map_round_trip->getMaxLogOdds(), config.max_log_odds);
    if constexpr (!std::is_same_v<TypeParam, HashedBlocks>) {
      EXPECT_EQ(map_round_trip->getTreeHeight(), config.tree_height);
    }
  }
}

TYPED_TEST(MapMsgConversionsTest, InsertionAndLeafVisitor) {
  constexpr int kNumRepetitions = 3;
  for (int i = 0; i < kNumRepetitions; ++i) {
    // Create a random map
    const auto config =
        ConfigGenerator::getRandomConfig<typename TypeParam::Config>();
    TypeParam map_original(config);
    const std::vector<Index3D> random_indices =
        GeometryGenerator::getRandomIndexVector<3>(
            1000u, 2000u, Index3D::Constant(-5000), Index3D::Constant(5000));
    for (const Index3D& index : random_indices) {
      const FloatingPoint update = TestFixture::getRandomUpdate();
      map_original.addToCellValue(index, update);
    }
    map_original.prune();

    // Serialize and deserialize
    wavemap_msgs::Map map_msg;
    ASSERT_TRUE(convert::mapToRosMsg(map_original, TestFixture::frame_id,
                                     TestFixture::stamp, map_msg));
    MapBase::Ptr map_base_round_trip;
    ASSERT_TRUE(convert::rosMsgToMap(map_msg, map_base_round_trip));
    ASSERT_TRUE(map_base_round_trip);

    // Check that both maps contain the same leaves
    map_base_round_trip->forEachLeaf(
        [&map_original](const OctreeIndex& node_index,
                        FloatingPoint round_trip_value) {
          if constexpr (std::is_same_v<TypeParam, HashedBlocks>) {
            EXPECT_EQ(node_index.height, 0);
            EXPECT_NEAR(round_trip_value,
                        map_original.getValueOrDefault(node_index.position),
                        TestFixture::kAcceptableReconstructionError);
          } else {
            EXPECT_NEAR(round_trip_value, map_original.getCellValue(node_index),
                        TestFixture::kAcceptableReconstructionError);
          }
        });

    // TODO(victorr): Remove this special case once deserializing directly
    //                into HashedChunkedWaveletOctrees is supported
    if (std::is_same_v<TypeParam, HashedChunkedWaveletOctree>) {
      HashedWaveletOctree::ConstPtr map_round_trip =
          std::dynamic_pointer_cast<HashedWaveletOctree>(map_base_round_trip);
      ASSERT_TRUE(map_round_trip);

      map_original.forEachLeaf([&map_round_trip](const OctreeIndex& node_index,
                                                 FloatingPoint original_value) {
        EXPECT_NEAR(original_value, map_round_trip->getCellValue(node_index),
                    TestFixture::kAcceptableReconstructionError);
      });
    } else {
      typename TypeParam::ConstPtr map_round_trip =
          std::dynamic_pointer_cast<TypeParam>(map_base_round_trip);
      ASSERT_TRUE(map_round_trip);

      map_original.forEachLeaf([&map_round_trip](const OctreeIndex& node_index,
                                                 FloatingPoint original_value) {
        if constexpr (std::is_same_v<TypeParam, HashedBlocks>) {
          EXPECT_EQ(node_index.height, 0);
          EXPECT_NEAR(original_value,
                      map_round_trip->getValueOrDefault(node_index.position),
                      TestFixture::kAcceptableReconstructionError);
        } else {
          EXPECT_NEAR(original_value, map_round_trip->getCellValue(node_index),
                      TestFixture::kAcceptableReconstructionError);
        }
      });
    }
  }
}

TYPED_TEST(MapMsgConversionsTest, RejectInvalidMapSettings) {
  const TypeParam map(
      ConfigGenerator::getRandomConfig<typename TypeParam::Config>());
  wavemap_msgs::Map map_msg;
  ASSERT_TRUE(convert::mapToRosMsg(map, TestFixture::frame_id,
                                   TestFixture::stamp, map_msg));
  for (auto& msg : map_msg.hashed_blocks) {
    msg.min_cell_width = -1.f;
  }
  for (auto& msg : map_msg.hashed_wavelet_octree) {
    msg.min_cell_width = -1.f;
  }

  MapBase::Ptr map_round_trip;
  EXPECT_FALSE(convert::rosMsgToMap(map_msg, map_round_trip));
  EXPECT_FALSE(map_round_trip);
}

class MalformedMapMsgTest : public ::testing::Test {
 protected:
  const Index3D kMalformedBlockCell{0, 0, 0};
  const Index3D kValidBlockCell{-1, -1, -1};

  // Create a map message with two blocks, one of which will be malformed
  template <typename MapT>
  static wavemap_msgs::Map createMapMsg(const Index3D& first_cell,
                                        const Index3D& second_cell) {
    MapT map(typename MapT::Config{});
    map.addToCellValue(first_cell, 1.f);
    map.addToCellValue(second_cell, 1.f);
    wavemap_msgs::Map map_msg;
    EXPECT_TRUE(convert::mapToRosMsg(map, "odom", ros::Time{1.0}, map_msg));
    return map_msg;
  }

  // Check that only the malformed block is dropped, including its old contents
  template <typename MapT>
  void expectOnlyMalformedBlockDropped(const wavemap_msgs::Map& map_msg) {
    auto map = std::make_shared<MapT>(typename MapT::Config{});
    map->addToCellValue(kMalformedBlockCell, 1.f);
    MapBase::Ptr map_base = map;
    EXPECT_FALSE(convert::rosMsgToMap(map_msg, map_base));
    ASSERT_TRUE(map_base);
    EXPECT_NEAR(map_base->getCellValue(kMalformedBlockCell), 0.f, 1e-3f);
    EXPECT_NEAR(map_base->getCellValue(kValidBlockCell), 1.f, 1e-3f);
  }
};

TEST_F(MalformedMapMsgTest, RejectMessagesWithoutExactlyOneMap) {
  MapBase::Ptr map;
  wavemap_msgs::Map map_msg;
  EXPECT_FALSE(convert::rosMsgToMap(map_msg, map));
  EXPECT_FALSE(map);

  // The message contains two maps of different types
  map_msg = createMapMsg<HashedBlocks>(kMalformedBlockCell, kValidBlockCell);
  map_msg.hashed_wavelet_octree =
      createMapMsg<HashedWaveletOctree>(kMalformedBlockCell, kValidBlockCell)
          .hashed_wavelet_octree;
  EXPECT_FALSE(convert::rosMsgToMap(map_msg, map));
  EXPECT_FALSE(map);
}

TEST_F(MalformedMapMsgTest, HashedBlockWithWrongNumberOfValues) {
  const auto map_msg =
      createMapMsg<HashedBlocks>(kMalformedBlockCell, kValidBlockCell);
  for (const int size_change : {-1, 1}) {
    auto malformed_map_msg = map_msg;
    auto& blocks = malformed_map_msg.hashed_blocks.front().blocks;
    ASSERT_EQ(blocks.size(), 2u);
    for (auto& block : blocks) {
      if (block.block_offset[0] == 0) {
        block.values.resize(block.values.size() + size_change, 1.f);
      }
    }
    expectOnlyMalformedBlockDropped<HashedBlocks>(malformed_map_msg);
  }
}

TEST_F(MalformedMapMsgTest, HashedWaveletOctreeBlockWithMalformedNodes) {
  const auto map_msg =
      createMapMsg<HashedWaveletOctree>(kMalformedBlockCell, kValidBlockCell);
  using Nodes = std::vector<wavemap_msgs::WaveletOctreeNode>;
  const std::vector<std::function<void(Nodes&)>> corruptions{
      [](Nodes& nodes) { nodes.clear(); },
      [](Nodes& nodes) { nodes.pop_back(); },
      [](Nodes& nodes) { nodes.emplace_back(); },
      [](Nodes& nodes) {
        // Add a child below the smallest cells of the map
        nodes.back().allocated_children_bitset = 1;
        nodes.emplace_back();
      }};
  for (const auto& corrupt : corruptions) {
    auto malformed_map_msg = map_msg;
    auto& blocks = malformed_map_msg.hashed_wavelet_octree.front().blocks;
    ASSERT_EQ(blocks.size(), 2u);
    for (auto& block : blocks) {
      if (block.root_node_offset.x == 0) {
        corrupt(block.nodes);
      }
    }
    expectOnlyMalformedBlockDropped<HashedWaveletOctree>(malformed_map_msg);
  }
}

TEST_F(MalformedMapMsgTest, KeepExistingMapIfSettingsAreInvalid) {
  auto map_msg =
      createMapMsg<HashedWaveletOctree>(kMalformedBlockCell, kValidBlockCell);
  map_msg.hashed_wavelet_octree.front().min_cell_width = -1.f;

  const MapBase::Ptr original_map =
      std::make_shared<HashedWaveletOctree>(HashedWaveletOctreeConfig{});
  MapBase::Ptr map = original_map;
  EXPECT_FALSE(convert::rosMsgToMap(map_msg, map));
  EXPECT_EQ(map, original_map);
}

TYPED_TEST(MapMsgConversionsTest, RemoveCellsThatAreNoLongerInTheMap) {
  const typename TypeParam::Config config{};
  const Index3D old_cell{0, 0, 0};
  const Index3D new_cell{100, 100, 100};
  TypeParam old_map(config);
  old_map.addToCellValue(old_cell, 1.f);
  TypeParam new_map(config);
  new_map.addToCellValue(new_cell, 1.f);

  // Receive both maps, one after the other
  MapBase::Ptr received_map;
  for (const auto* map : {&old_map, &new_map}) {
    wavemap_msgs::Map map_msg;
    ASSERT_TRUE(convert::mapToRosMsg(*map, TestFixture::frame_id,
                                     TestFixture::stamp, map_msg));
    ASSERT_TRUE(convert::rosMsgToMap(map_msg, received_map));
  }

  EXPECT_NEAR(received_map->getCellValue(old_cell), 0.f, 1e-3f);
  EXPECT_NEAR(received_map->getCellValue(new_cell), 1.f, 1e-3f);
}

TEST(MapMsgConversionsLegacyTest, RejectsWaveletOctreeMsgs) {
  wavemap_msgs::Map map_msg;
  auto& octree_msg = map_msg.wavelet_octree.emplace_back();
  octree_msg.min_cell_width = 0.1f;
  octree_msg.min_log_odds = -2.f;
  octree_msg.max_log_odds = 4.f;
  octree_msg.tree_height = 14;
  octree_msg.nodes.emplace_back();

  MapBase::Ptr map = std::make_shared<HashedBlocks>(MapBaseConfig{});
  EXPECT_FALSE(convert::rosMsgToMap(map_msg, map));
  EXPECT_EQ(map, nullptr);
}
}  // namespace wavemap
