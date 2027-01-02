#include <unistd.h>

#include <chrono>
#include <filesystem>
#include <future>
#include <memory>
#include <string>

#include <gtest/gtest.h>
#include <std_srvs/srv/trigger.hpp>
#include <wavemap/core/data_structure/pointcloud.h>
#include <wavemap/core/map/hashed_blocks.h>
#include <wavemap/core/map/hashed_chunked_wavelet_octree.h>
#include <wavemap/io/file_conversions.h>
#include <wavemap_msgs/msg/map.hpp>
#include <wavemap_msgs/srv/file_path.hpp>

#include "wavemap_ros/ros_server.h"
#include "wavemap_ros/test/ros_test_base.h"

namespace wavemap {
class RosServerTest : public RosTestBase {
 protected:
  const std::string kConfig = R"(
      map: {type: hashed_chunked_wavelet_octree, min_cell_width: {meters: 0.1}}
      measurement_integrators:
        integrator: {integration_method: {type: ray_tracing_integrator}}
      )";
  const Index3D kSavedCell{10, 20, 30};

  const std::filesystem::path map_path_ =
      std::filesystem::temp_directory_path() /
      ("wavemap_ros_test_" + std::to_string(getpid()) + ".wvmp");

  void TearDown() override { std::filesystem::remove(map_path_); }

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
  static FloatingPoint integratePoint(RosServer& server) {
    PosedPointcloud<> pointcloud(Transformation3D{});
    pointcloud.resize(1);
    pointcloud[0] = Point3D{2.05f, 0.05f, 0.05f};
    EXPECT_TRUE(server.getPipeline().runPipeline({"integrator"}, pointcloud));
    return server.getMap()->getCellValue({20, 0, 0});
  }

  // Call one of the server's services. Returns a nullptr if there's no answer.
  template <typename ServiceT>
  typename ServiceT::Response::SharedPtr callService(
      const std::string& name,
      typename ServiceT::Request::SharedPtr request =
          std::make_shared<typename ServiceT::Request>()) {
    const auto client = node_->create_client<ServiceT>(name);
    EXPECT_TRUE(spinUntil([&] { return client->service_is_ready(); }));
    auto future = client->async_send_request(request);
    const auto is_done = [&] {
      return future.wait_for(std::chrono::seconds(0)) ==
             std::future_status::ready;
    };
    return spinUntil(is_done) ? future.get() : nullptr;
  }
};

TEST_F(RosServerTest, CreateServerFromEachShippedConfig) {
  int num_configs = 0;
  for (const auto& file : std::filesystem::directory_iterator(CONFIG_DIR)) {
    const auto params = convert::yamlFileToParams(file.path());
    ASSERT_TRUE(params) << file.path();
    const auto server = RosServer::create(node_, *params);
#ifndef LIVOX_AVAILABLE
    if (file.path().filename() == "wavemap_livox_mid360.yaml") {
      EXPECT_FALSE(server) << "Should require Livox's driver";
      continue;
    }
#endif
    EXPECT_TRUE(server) << file.path();
    ++num_configs;
  }
  EXPECT_GT(num_configs, 0);
}

TEST_F(RosServerTest, RejectInvalidConfigs) {
  ASSERT_TRUE(createServer(kConfig));

  const std::string input = "inputs: [{type: pointcloud_topic, ";
  const std::string integrator = "measurement_integrator_names: integrator, ";
  for (const std::string& section : {
           // General
           std::string{"general: {num_threads: 0}"},
           std::string{"general: []"},
           std::string{"unknown_section: {}"},
           // Map operations
           std::string{"map_operations: {type: prune_map}"},
           std::string{"map_operations: [{type: unknown}]"},
           std::string{"map_operations: [{once_every: {seconds: 1.0}}]"},
           std::string{"map_operations: [{type: crop_map}]"},
           std::string{"map_operations: [{type: publish_map, topic: 'a b'}]"},
           // Inputs
           std::string{"inputs: [{type: unknown}]"},
           input + "topic_name: points}]",
           input + "measurement_integrator_names: unknown, topic_name: a}]",
           input + integrator + "topic_name: 'a b'}]",
           input + integrator + "topic_name: a, undistort_motion: true}]",
           input + integrator +
               "topic_name: a, max_wait_for_pose: {seconds: 10.0}}]",
           "inputs: [{type: depth_image_topic, " + integrator +
               "topic_name: a, image_transport_hints: unknown}]",
       }) {
    EXPECT_FALSE(createServer(kConfig + section)) << section;
  }

  // The map is required
  EXPECT_FALSE(createServer("general: {world_frame: odom}"));
  EXPECT_FALSE(createServer("map: {type: unknown}"));
  EXPECT_FALSE(createServer(
      "map: {type: hashed_blocks, min_cell_width: {meters: -0.1}}"));
  // Measurement integrators must be valid
  EXPECT_FALSE(createServer(
      "{map: {type: hashed_blocks, min_cell_width: {meters: 0.1}}, "
      "measurement_integrators: {a: {integration_method: {type: unknown}}}}"));
}

TEST_F(RosServerTest, KeepMappingIntoLoadedMap) {
  saveMap<HashedChunkedWaveletOctree>();
  const auto server = createServer(kConfig);
  ASSERT_TRUE(server);
  ASSERT_TRUE(server->loadMap(map_path_));

  ASSERT_TRUE(
      std::dynamic_pointer_cast<HashedChunkedWaveletOctree>(server->getMap()));
  EXPECT_NEAR(server->getMap()->getCellValue(kSavedCell), 1.f, 1e-3f);
  EXPECT_GT(integratePoint(*server), 0.1f);
}

TEST_F(RosServerTest, PublishLoadedMapToExistingSubscribers) {
  size_t num_received_blocks = 0;
  const auto sub = node_->create_subscription<wavemap_msgs::msg::Map>(
      "~/map", 10, [&](const wavemap_msgs::msg::Map& msg) {
        for (const auto& octree : msg.hashed_wavelet_octree) {
          num_received_blocks += octree.blocks.size();
        }
      });
  saveMap<HashedChunkedWaveletOctree>();
  const auto server =
      createServer(kConfig + "map_operations: [{type: publish_map}]");
  ASSERT_TRUE(server);
  ASSERT_TRUE(spinUntil([&] { return 0 < sub->get_publisher_count(); }));
  ASSERT_TRUE(server->loadMap(map_path_));
  ASSERT_TRUE(spinUntil([&] { return 0 < num_received_blocks; }));
  EXPECT_EQ(num_received_blocks, 1);
}

TEST_F(RosServerTest, KeepCurrentMapIfLoadingFails) {
  const auto server = createServer(kConfig);
  ASSERT_TRUE(server);
  const auto original_map = server->getMap();

  // The file doesn't exist
  EXPECT_FALSE(server->loadMap(map_path_));
  EXPECT_EQ(server->getMap(), original_map);

  // The file contains a different type of map than the server is configured for
  saveMap<HashedBlocks>();
  EXPECT_FALSE(server->loadMap(map_path_));
  EXPECT_EQ(server->getMap(), original_map);

  EXPECT_GT(integratePoint(*server), 0.1f);
}

TEST_F(RosServerTest, SaveResetAndLoadMapThroughServices) {
  using std_srvs::srv::Trigger;
  using wavemap_msgs::srv::FilePath;
  const auto server =
      createServer(kConfig + "general: {allow_reset_map_service: true}");
  ASSERT_TRUE(server);
  server->getMap()->addToCellValue(kSavedCell, 1.f);

  const auto file_path_request = std::make_shared<FilePath::Request>();
  file_path_request->file_path = map_path_;
  const auto save_response =
      callService<FilePath>("~/save_map", file_path_request);
  ASSERT_TRUE(save_response);
  EXPECT_TRUE(save_response->success);

  const auto reset_response = callService<Trigger>("~/reset_map");
  ASSERT_TRUE(reset_response);
  EXPECT_TRUE(reset_response->success);
  EXPECT_TRUE(server->getMap()->empty());

  const auto load_response =
      callService<FilePath>("~/load_map", file_path_request);
  ASSERT_TRUE(load_response);
  EXPECT_TRUE(load_response->success);
  EXPECT_NEAR(server->getMap()->getCellValue(kSavedCell), 1.f, 1e-3f);
}

TEST_F(RosServerTest, OnlyResetMapIfAllowed) {
  const auto server = createServer(kConfig);
  ASSERT_TRUE(server);
  server->getMap()->addToCellValue(kSavedCell, 1.f);
  const auto response = callService<std_srvs::srv::Trigger>("~/reset_map");
  ASSERT_TRUE(response);
  EXPECT_FALSE(response->success);
  EXPECT_FALSE(server->getMap()->empty());
}
}  // namespace wavemap
