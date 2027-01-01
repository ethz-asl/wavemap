#include <unistd.h>

#include <array>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "wavemap/core/common.h"
#include "wavemap/core/map/hashed_blocks.h"
#include "wavemap/core/map/hashed_chunked_wavelet_octree.h"
#include "wavemap/core/map/hashed_wavelet_octree.h"
#include "wavemap/core/map/map_base.h"
#include "wavemap/io/file_conversions.h"
#include "wavemap/test/config_generator.h"
#include "wavemap/test/fixture_base.h"
#include "wavemap/test/geometry_generator.h"

namespace wavemap {
template <typename MapType>
class FileConversionsTest : public FixtureBase,
                            public GeometryGenerator,
                            public ConfigGenerator {
 protected:
  static constexpr FloatingPoint kAcceptableReconstructionError = 5e-2f;
  // NOTE: The process ID avoids collisions when CTest runs tests in parallel.
  const std::filesystem::path temporary_file_path_ =
      std::filesystem::temp_directory_path() /
      ("wavemap_test_" + std::to_string(getpid()) + ".wvmp");

  // Chunked maps are only loaded as such if the output already is one
  static MapBase::Ptr getEmptyMapToLoadInto() {
    return std::make_shared<MapType>(typename MapType::Config{});
  }

  void TearDown() override { std::filesystem::remove(temporary_file_path_); }
};

using MapTypes = ::testing::Types<HashedBlocks, HashedWaveletOctree,
                                  HashedChunkedWaveletOctree>;
TYPED_TEST_SUITE(FileConversionsTest, MapTypes, );

TYPED_TEST(FileConversionsTest, MetadataPreservation) {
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
  ASSERT_TRUE(io::mapToFile(*map_base, this->temporary_file_path_));
  MapBase::Ptr map_base_round_trip = this->getEmptyMapToLoadInto();
  ASSERT_TRUE(io::fileToMap(this->temporary_file_path_, map_base_round_trip));
  ASSERT_TRUE(map_base_round_trip);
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

TYPED_TEST(FileConversionsTest, StorageFormatIdsAreStable) {
  // NOTE: These IDs are part of the file format. Changing them would make all
  //       previously saved maps unreadable.
  constexpr int32_t kExpectedId =
      std::is_same_v<TypeParam, HashedBlocks> ? 2 : 1;
  const TypeParam map(
      ConfigGenerator::getRandomConfig<typename TypeParam::Config>());
  ASSERT_TRUE(io::mapToFile(map, this->temporary_file_path_));

  int32_t id = -1;
  std::ifstream file(this->temporary_file_path_, std::ifstream::binary);
  ASSERT_TRUE(file.read(reinterpret_cast<char*>(&id), sizeof(id)));
  EXPECT_EQ(id, kExpectedId);
}

TYPED_TEST(FileConversionsTest, InsertionAndLeafVisitor) {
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
    ASSERT_TRUE(io::mapToFile(map_original, this->temporary_file_path_));
    MapBase::Ptr map_base_round_trip = this->getEmptyMapToLoadInto();
    ASSERT_TRUE(io::fileToMap(this->temporary_file_path_, map_base_round_trip));
    ASSERT_TRUE(map_base_round_trip);
    typename TypeParam::ConstPtr map_round_trip =
        std::dynamic_pointer_cast<TypeParam>(map_base_round_trip);
    ASSERT_TRUE(map_round_trip);

    // Check that both maps contain the same leaves
    map_round_trip->forEachLeaf(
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

TYPED_TEST(FileConversionsTest, RejectTruncatedFile) {
  TypeParam map(ConfigGenerator::getRandomConfig<typename TypeParam::Config>());
  map.addToCellValue(Index3D{-1, 2, 3}, 1.f);
  ASSERT_TRUE(io::mapToFile(map, this->temporary_file_path_));

  const auto file_size = std::filesystem::file_size(this->temporary_file_path_);
  for (const auto truncated_size : {file_size - 1, file_size / 2, file_size / 8,
                                    std::uintmax_t{1}, std::uintmax_t{0}}) {
    std::filesystem::resize_file(this->temporary_file_path_, truncated_size);
    MapBase::Ptr loaded_map = this->getEmptyMapToLoadInto();
    EXPECT_FALSE(io::fileToMap(this->temporary_file_path_, loaded_map))
        << "For a file truncated from " << file_size << " to " << truncated_size
        << " bytes";
  }
}

TYPED_TEST(FileConversionsTest, RejectInvalidMapSettings) {
  TypeParam map(ConfigGenerator::getRandomConfig<typename TypeParam::Config>());
  ASSERT_TRUE(io::mapToFile(map, this->temporary_file_path_));

  // Overwrite the cell width, which directly follows the map type
  {
    std::fstream file(this->temporary_file_path_,
                      std::ios::in | std::ios::out | std::ios::binary);
    io::streamable::StorageFormat::read(file);
    file.seekp(file.tellg());
    const io::streamable::Float invalid_cell_width = -1.f;
    file.write(reinterpret_cast<const char*>(&invalid_cell_width),
               sizeof(invalid_cell_width));
    ASSERT_TRUE(file.good());
  }

  MapBase::Ptr loaded_map = this->getEmptyMapToLoadInto();
  EXPECT_FALSE(io::fileToMap(this->temporary_file_path_, loaded_map));
}

using HashedChunkedFileConversionsTest =
    FileConversionsTest<HashedChunkedWaveletOctree>;

TEST_F(HashedChunkedFileConversionsTest, LoadAsHashedWaveletOctreeByDefault) {
  HashedChunkedWaveletOctree map(
      ConfigGenerator::getRandomConfig<HashedChunkedWaveletOctreeConfig>());
  const Index3D index{-1, 2, 3};
  map.addToCellValue(index, 1.f);
  ASSERT_TRUE(io::mapToFile(map, temporary_file_path_));

  MapBase::Ptr loaded_map;
  ASSERT_TRUE(io::fileToMap(temporary_file_path_, loaded_map));
  ASSERT_TRUE(std::dynamic_pointer_cast<HashedWaveletOctree>(loaded_map));
  EXPECT_NEAR(loaded_map->getCellValue(index), map.getCellValue(index),
              kAcceptableReconstructionError);
}

TEST(FileConversionsLegacyTest, RejectsWaveletOctreeFiles) {
  const std::filesystem::path file_path =
      std::filesystem::temp_directory_path() /
      ("wavemap_test_" + std::to_string(getpid()) + "_legacy.wvmp");

  // Write a complete file in the format of the removed WaveletOctree
  {
    const int32_t storage_format_id = 0;
    const std::array<float, 3> cell_width_and_log_odds_limits{0.1f, -2.f, 4.f};
    const int32_t tree_height = 14;
    const std::array<float, 8> root_scale_and_details{1.f};
    const uint8_t allocated_children_bitset = 0;
    std::ofstream file(file_path, std::ofstream::binary);
    const auto write = [&file](const auto& value) {
      file.write(reinterpret_cast<const char*>(&value), sizeof(value));
    };
    write(storage_format_id);
    write(cell_width_and_log_odds_limits);
    write(tree_height);
    write(root_scale_and_details);
    write(allocated_children_bitset);
    ASSERT_TRUE(file.good());
  }

  MapBase::Ptr map = std::make_shared<HashedBlocks>(MapBaseConfig{});
  EXPECT_FALSE(io::fileToMap(file_path, map));
  EXPECT_EQ(map, nullptr);
  std::filesystem::remove(file_path);
}
}  // namespace wavemap
