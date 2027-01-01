#include <memory>
#include <vector>

#include <gtest/gtest.h>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_srvs/srv/empty.hpp>
#include <wavemap/core/map/hashed_blocks.h>
#include <wavemap/core/map/hashed_chunked_wavelet_octree.h>
#include <wavemap/core/map/hashed_wavelet_octree.h>
#include <wavemap_msgs/msg/map.hpp>
#include <wavemap_ros_conversions/map_msg_conversions.h>
#include <wavemap_ros_conversions/sensor_msg_conversions.h>

#include "wavemap_ros/map_operations/crop_map_operation.h"
#include "wavemap_ros/map_operations/publish_map_operation.h"
#include "wavemap_ros/map_operations/publish_pointcloud_operation.h"
#include "wavemap_ros/test/ros_test_base.h"

namespace wavemap {
template <typename MapT>
std::shared_ptr<MapT> createMap() {
  typename MapT::Config config;
  config.min_cell_width = 0.1f;
  return std::make_shared<MapT>(config);
}

template <typename MapT>
class PublishMapOperationTest : public RosTestBase {
 protected:
  // Cells that each lie in a different block
  const Index3D kFirstCell{10, 20, 30};
  const Index3D kSecondCell{-200, 20, 30};
  const Index3D kThirdCell{10, 20, 300};

  const std::shared_ptr<MapT> map_ = createMap<MapT>();

  // Received map, and number of blocks in each message that was received
  MapBase::Ptr received_map_;
  std::vector<size_t> num_received_blocks_;
  const rclcpp::Subscription<wavemap_msgs::msg::Map>::SharedPtr map_sub_ =
      node_->create_subscription<wavemap_msgs::msg::Map>(
          "~/map", 100, [this](const wavemap_msgs::msg::Map& msg) {
            EXPECT_EQ(msg.header.frame_id, kWorldFrame);
            EXPECT_TRUE(convert::rosMsgToMap(msg, received_map_));
            num_received_blocks_.emplace_back(
                msg.hashed_wavelet_octree.front().blocks.size());
          });

  std::unique_ptr<PublishMapOperation> createOperation(
      int max_num_blocks_per_msg) {
    PublishMapOperationConfig config;
    config.max_num_blocks_per_msg = max_num_blocks_per_msg;
    auto operation = std::make_unique<PublishMapOperation>(
        config, node_, map_, std::make_shared<ThreadPool>(2), kWorldFrame);
    EXPECT_TRUE(spinUntil([&] { return 0 < map_sub_->get_publisher_count(); }));
    return operation;
  }

  bool waitForMessages(size_t count) {
    return spinUntil([&] { return count <= num_received_blocks_.size(); });
  }
};

using OctreeTypes =
    ::testing::Types<HashedWaveletOctree, HashedChunkedWaveletOctree>;
TYPED_TEST_SUITE(PublishMapOperationTest, OctreeTypes, );

TYPED_TEST(PublishMapOperationTest, OnlyPublishChangedBlocks) {
  const auto operation = this->createOperation(1000);
  this->map_->addToCellValue(this->kFirstCell, 1.f);
  this->map_->addToCellValue(this->kSecondCell, 1.f);
  operation->run(/*force_run=*/true);
  this->map_->addToCellValue(this->kSecondCell, 1.f);
  operation->run(/*force_run=*/true);

  ASSERT_TRUE(this->waitForMessages(2));
  EXPECT_EQ(this->num_received_blocks_, (std::vector<size_t>{2, 1}));
  EXPECT_NEAR(this->received_map_->getCellValue(this->kFirstCell), 1.f, 1e-4f);
  EXPECT_NEAR(this->received_map_->getCellValue(this->kSecondCell), 2.f, 1e-4f);
}

TYPED_TEST(PublishMapOperationTest, SplitLargeMapsOverMultipleMessages) {
  const auto operation = this->createOperation(2);
  for (const Index3D& cell :
       {this->kFirstCell, this->kSecondCell, this->kThirdCell}) {
    this->map_->addToCellValue(cell, 1.f);
  }
  operation->run(/*force_run=*/true);

  ASSERT_TRUE(this->waitForMessages(2));
  EXPECT_EQ(this->num_received_blocks_, (std::vector<size_t>{2, 1}));
  for (const Index3D& cell :
       {this->kFirstCell, this->kSecondCell, this->kThirdCell}) {
    EXPECT_NEAR(this->received_map_->getCellValue(cell), 1.f, 1e-4f);
  }
}

TYPED_TEST(PublishMapOperationTest, PublishRemovedBlocks) {
  const auto operation = this->createOperation(1000);
  this->map_->addToCellValue(this->kFirstCell, 1.f);
  operation->run(/*force_run=*/true);
  ASSERT_TRUE(this->waitForMessages(1));
  EXPECT_FALSE(this->received_map_->empty());

  this->map_->clear();
  operation->run(/*force_run=*/true);
  ASSERT_TRUE(this->waitForMessages(2));
  EXPECT_TRUE(this->received_map_->empty());
}

TYPED_TEST(PublishMapOperationTest, PublishFullMapOnRequest) {
  const auto operation = this->createOperation(1000);
  this->map_->addToCellValue(this->kFirstCell, 1.f);
  operation->run(/*force_run=*/true);
  this->map_->addToCellValue(this->kSecondCell, 1.f);
  operation->run(/*force_run=*/true);
  ASSERT_TRUE(this->waitForMessages(2));

  using std_srvs::srv::Empty;
  const auto client =
      this->node_->template create_client<Empty>("~/map_request_full");
  ASSERT_TRUE(this->spinUntil([&] { return client->service_is_ready(); }));
  client->async_send_request(std::make_shared<Empty::Request>());
  ASSERT_TRUE(this->waitForMessages(3));
  EXPECT_EQ(this->num_received_blocks_, (std::vector<size_t>{1, 1, 2}));
}

template <typename MapT>
class CropMapOperationTest : public RosTestBase {};

using HashedMapTypes = ::testing::Types<HashedBlocks, HashedWaveletOctree,
                                        HashedChunkedWaveletOctree>;
TYPED_TEST_SUITE(CropMapOperationTest, HashedMapTypes, );

TYPED_TEST(CropMapOperationTest, OnlyRemoveDistantBlocks) {
  const auto map = createMap<TypeParam>();
  const auto transformer =
      std::make_shared<TfTransformer>(this->node_, /*listen_to_tf=*/false);
  CropMapOperationConfig config;
  config.remove_blocks_beyond_distance = 10.f;
  CropMapOperation operation(config, map, transformer, this->kWorldFrame);

  // Cells at 1m, 9m and 30m from the robot, which is at x = -20m
  const Index3D close_cell{-190, 0, 0};
  const Index3D boundary_cell{-110, 0, 0};
  const Index3D distant_cell{100, 0, 0};
  for (const Index3D& cell : {close_cell, boundary_cell, distant_cell}) {
    map->addToCellValue(cell, 1.f);
  }

  // Keep the whole map if the robot's pose is unknown
  operation.run(/*force_run=*/true);
  EXPECT_NEAR(map->getCellValue(distant_cell), 1.f, 1e-4f);

  this->addPose(*transformer, "body", 100.0, {-20.f, 0.f, 0.f});
  operation.run(/*force_run=*/true);
  EXPECT_NEAR(map->getCellValue(close_cell), 1.f, 1e-4f);
  EXPECT_NEAR(map->getCellValue(boundary_cell), 1.f, 1e-4f);
  EXPECT_EQ(map->getCellValue(distant_cell), 0.f);
}

template <typename MapT>
class PublishPointcloudOperationTest : public RosTestBase {};
TYPED_TEST_SUITE(PublishPointcloudOperationTest, HashedMapTypes, );

TYPED_TEST(PublishPointcloudOperationTest, PublishCentersOfOccupiedCells) {
  const auto map = createMap<TypeParam>();
  map->addToCellValue({-10, 20, 30}, 1.f);
  map->addToCellValue({40, 50, 60}, -1.f);

  sensor_msgs::msg::PointCloud2::ConstSharedPtr msg;
  const auto sub =
      this->node_->template create_subscription<sensor_msgs::msg::PointCloud2>(
          "~/obstacle_pointcloud", 10,
          [&](const sensor_msgs::msg::PointCloud2::ConstSharedPtr received) {
            msg = received;
          });
  PublishPointcloudOperation operation({}, this->node_, map, this->kWorldFrame);
  ASSERT_TRUE(this->spinUntil([&] { return 0 < sub->get_publisher_count(); }));
  operation.run(/*force_run=*/true);
  ASSERT_TRUE(this->spinUntil([&] { return msg != nullptr; }));

  EXPECT_EQ(msg->header.frame_id, this->kWorldFrame);
  const auto pointcloud = convert::rosMsgToStampedPointcloud(*msg);
  ASSERT_TRUE(pointcloud);
  ASSERT_EQ(pointcloud->getPoints().size(), 1);
  EXPECT_TRUE(pointcloud->getPoints().front().position.isApprox(
      Point3D{-0.95f, 2.05f, 3.05f}, 1e-4f));
}
}  // namespace wavemap
