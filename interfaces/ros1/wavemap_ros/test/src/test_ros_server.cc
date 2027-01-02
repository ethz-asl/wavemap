#include <unistd.h>

#include <filesystem>
#include <memory>
#include <string>

#include <gtest/gtest.h>
#include <ros/ros.h>
#include <wavemap/core/data_structure/pointcloud.h>
#include <wavemap/core/map/hashed_blocks.h>
#include <wavemap/core/map/hashed_chunked_wavelet_octree.h>
#include <wavemap/io/file_conversions.h>
#include <wavemap_msgs/Map.h>

#include "wavemap_ros/ros_server.h"

namespace wavemap {
class RosServerTest : public ::testing::Test {
 protected:
  const std::string kIntegratorName = "integrator";
  const Index3D kSavedCell{10, 20, 30};

  ros::NodeHandle nh_;
  ros::NodeHandle nh_private_{"~"};
  const std::filesystem::path map_path_ =
      std::filesystem::temp_directory_path() /
      ("wavemap_ros_test_" + std::to_string(getpid()) + ".wvmp");

  void SetUp() override {
    nh_private_.setParam("map/type", "hashed_chunked_wavelet_octree");
    nh_private_.setParam("map/min_cell_width/meters", 0.1);
    nh_private_.setParam("measurement_integrators/" + kIntegratorName +
                             "/integration_method/type",
                         "ray_tracing_integrator");
  }

  void TearDown() override {
    std::filesystem::remove(map_path_);
    nh_private_.deleteParam("map_operations");
  }

  // Process callbacks until the condition is met or 5 seconds have passed
  template <typename ConditionT>
  static void waitUntil(ConditionT condition) {
    const auto timeout = ros::WallTime::now() + ros::WallDuration(5.0);
    while (!condition() && ros::WallTime::now() < timeout) {
      ros::spinOnce();
      ros::WallDuration(0.01).sleep();
    }
  }

  // Save a map in which one cell is occupied
  template <typename MapT>
  void saveMap() const {
    typename MapT::Config config;
    config.min_cell_width = 0.1f;
    MapT map(config);
    map.addToCellValue(kSavedCell, 1.f);
    ASSERT_TRUE(io::mapToFile(map, map_path_));
  }

  // Integrate a single point, and return the value of the cell it falls in
  FloatingPoint integratePoint(RosServer& server) const {
    PosedPointcloud<> pointcloud(Transformation3D{});
    pointcloud.resize(1);
    pointcloud[0] = Point3D{2.05f, 0.05f, 0.05f};
    EXPECT_TRUE(
        server.getPipeline().runPipeline({kIntegratorName}, pointcloud));
    return server.getMap()->getCellValue({20, 0, 0});
  }
};

TEST_F(RosServerTest, KeepMappingIntoLoadedMap) {
  saveMap<HashedChunkedWaveletOctree>();
  RosServer server(nh_, nh_private_);
  ASSERT_TRUE(server.loadMap(map_path_));

  ASSERT_TRUE(
      std::dynamic_pointer_cast<HashedChunkedWaveletOctree>(server.getMap()));
  EXPECT_NEAR(server.getMap()->getCellValue(kSavedCell), 1.f, 1e-3f);
  EXPECT_GT(integratePoint(server), 0.1f);
}

TEST_F(RosServerTest, PublishLoadedMapToExistingSubscribers) {
  size_t num_received_blocks = 0;
  const ros::Subscriber sub = nh_private_.subscribe<wavemap_msgs::Map>(
      "map", 10, [&](const wavemap_msgs::Map::ConstPtr& msg) {
        for (const auto& octree : msg->hashed_wavelet_octree) {
          num_received_blocks += octree.blocks.size();
        }
      });
  XmlRpc::XmlRpcValue operations;
  operations[0]["type"] = "publish_map";
  operations[0]["once_every"]["seconds"] = 1.0;
  operations[0]["topic"] = "map";
  nh_private_.setParam("map_operations", operations);

  saveMap<HashedChunkedWaveletOctree>();
  RosServer server(nh_, nh_private_);
  waitUntil([&] { return 0 < sub.getNumPublishers(); });
  ASSERT_TRUE(server.loadMap(map_path_));
  waitUntil([&] { return 0 < num_received_blocks; });
  EXPECT_EQ(num_received_blocks, 1);
}

TEST_F(RosServerTest, KeepCurrentMapIfLoadingFails) {
  RosServer server(nh_, nh_private_);
  const auto original_map = server.getMap();

  // The file doesn't exist
  EXPECT_FALSE(server.loadMap(map_path_));
  EXPECT_EQ(server.getMap(), original_map);

  // The file contains a different type of map than the server is configured for
  saveMap<HashedBlocks>();
  EXPECT_FALSE(server.loadMap(map_path_));
  EXPECT_EQ(server.getMap(), original_map);

  EXPECT_GT(integratePoint(server), 0.1f);
}

TEST_F(RosServerTest, OnlyAbortAtStartupIfAnIntegratorIsInvalid) {
  const std::string type_param =
      "measurement_integrators/" + kIntegratorName + "/integration_method/type";

  // If the params become invalid while the server is running, it stays up
  saveMap<HashedChunkedWaveletOctree>();
  RosServer server(nh_, nh_private_);
  nh_private_.setParam(type_param, "unknown_integrator");
  EXPECT_TRUE(server.loadMap(map_path_));
  EXPECT_FALSE(server.getPipeline().hasIntegrator(kIntegratorName));
  EXPECT_NEAR(server.getMap()->getCellValue(kSavedCell), 1.f, 1e-3f);

  // A new server refuses to start
  EXPECT_DEATH(RosServer(nh_, nh_private_), "addConfiguredIntegrators");
}
}  // namespace wavemap
