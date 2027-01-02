#include <unistd.h>

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <memory>
#include <optional>
#include <random>
#include <string>
#include <tuple>
#include <vector>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <gtest/gtest.h>
#include <rosbag2_cpp/writer.hpp>
#include <rosbag2_transport/reader_writer_factory.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <wavemap/core/utils/time/map_time.h>
#include <wavemap_ros_conversions/sensor_msg_conversions.h>

#include "wavemap_ros/ros_server.h"
#include "wavemap_ros/test/ros_test_base.h"
#include "wavemap_ros/utils/bag_processing.h"

namespace wavemap {
class BagProcessingTest : public RosTestBase {
 protected:
  const std::string kConfig = R"(
      map: {type: hashed_chunked_wavelet_octree, min_cell_width: {meters: 0.1}}
      measurement_integrators:
        lidar: {integration_method: {type: ray_tracing_integrator}}
      )";
  const std::string kInput =
      "inputs: [{type: pointcloud_topic, topic_name: points, "
      "measurement_integrator_names: lidar}]";

  const std::filesystem::path bag_dir_ =
      std::filesystem::temp_directory_path() /
      ("wavemap_bag_test_" + std::to_string(getpid()));

  void SetUp() override { std::filesystem::create_directory(bag_dir_); }
  void TearDown() override {
    setMapTime(std::nullopt);
    std::filesystem::remove_all(bag_dir_);
  }

  std::string getBagPath(const std::string& name) const {
    return bag_dir_ / name;
  }
  std::unique_ptr<rosbag2_cpp::Writer> createBag(
      const std::string& name, const std::string& compression_mode = "") const {
    rosbag2_transport::RecordOptions options;
    options.compression_mode = compression_mode;
    options.compression_format = compression_mode.empty() ? "" : "zstd";
    auto writer = rosbag2_transport::ReaderWriterFactory::make_writer(options);
    rosbag2_storage::StorageOptions storage_options;
    storage_options.uri = getBagPath(name);
    writer->open(storage_options);
    return writer;
  }

  static rclcpp::Time toRosTime(double time) {
    return rclcpp::Time(static_cast<int64_t>(time * 1e9));
  }

  // Record a pointcloud, with points that are relative to the lidar
  static void writePointcloud(rosbag2_cpp::Writer& bag, double time,
                              const std::vector<Point3D>& points) {
    bag.write(convert::pointcloudToRosMsg(Pointcloud<>(points), "lidar",
                                          toRosTime(time)),
              "/points", toRosTime(time));
  }

  // Record a transform. Note that it is often recorded after the time for which
  // it is valid, just like when recording the output of an odometry system.
  static void writeTransform(rosbag2_cpp::Writer& bag, const std::string& topic,
                             const std::string& parent,
                             const std::string& child, double time,
                             double recording_time, FloatingPoint x) {
    tf2_msgs::msg::TFMessage msg;
    auto& transform = msg.transforms.emplace_back();
    transform.header.stamp = toRosTime(time);
    transform.header.frame_id = parent;
    transform.child_frame_id = child;
    transform.transform.translation.x = x;
    transform.transform.rotation.w = 1.0;
    bag.write(msg, topic, toRosTime(recording_time));
  }
  void writePose(rosbag2_cpp::Writer& bag, double time, double recording_time,
                 FloatingPoint x) const {
    writeTransform(bag, "/tf", kWorldFrame, "base", time, recording_time, x);
  }
  // Mount the lidar 1m in front of the robot's base
  static void writeLidarMount(rosbag2_cpp::Writer& bag, double recording_time) {
    writeTransform(bag, "/tf_static", "base", "lidar", recording_time,
                   recording_time, 1.f);
  }

  static bool isOccupied(RosServer& server, const Index3D& cell) {
    return 0.1f < server.getMap()->getCellValue(cell);
  }
};

TEST_F(BagProcessingTest, IntegrateAllMeasurementsAtTheirPose) {
  {
    const auto bag = createBag("bag");
    writeLidarMount(*bag, 99.0);
    writePointcloud(*bag, 100.0, {{2.05f, 0.05f, 0.05f}});
    writePointcloud(*bag, 100.5, {{2.05f, 1.05f, 0.05f}});
    writePose(*bag, 100.0, 100.6, 1.f);
    // NOTE: The last pose is recorded after the last pointcloud.
    writePointcloud(*bag, 101.0, {{2.05f, 2.05f, 0.05f}});
    writePose(*bag, 101.0, 101.1, 2.f);
  }
  const auto server = createServer(kConfig + kInput);
  ASSERT_TRUE(server);
  ASSERT_TRUE(processBags({getBagPath("bag")}, *node_, *server));

  EXPECT_TRUE(isOccupied(*server, {40, 0, 0}));
  EXPECT_TRUE(isOccupied(*server, {45, 10, 0}));
  EXPECT_TRUE(isOccupied(*server, {50, 20, 0}));
  EXPECT_EQ(server->getInputs().front()->getNumIntegratedMeasurements(), 3);
}

TEST_F(BagProcessingTest, DropMeasurementsWithoutPose) {
  {
    const auto bag = createBag("bag");
    writeLidarMount(*bag, 99.0);
    writePointcloud(*bag, 100.0, {{2.05f, 0.05f, 0.05f}});
    writePose(*bag, 100.1, 100.1, 0.f);
    writePointcloud(*bag, 100.1, {{2.05f, 1.05f, 0.05f}});
    writePointcloud(*bag, 100.2, {{2.05f, 2.05f, 0.05f}});
  }
  const auto server = createServer(kConfig + kInput);
  ASSERT_TRUE(server);
  ASSERT_TRUE(processBags({getBagPath("bag")}, *node_, *server));

  // NOTE: Dropping the first pointcloud should not affect the second one.
  EXPECT_FALSE(isOccupied(*server, {30, 0, 0}));
  EXPECT_TRUE(isOccupied(*server, {30, 10, 0}));
  EXPECT_FALSE(isOccupied(*server, {30, 20, 0}));
  EXPECT_EQ(server->getInputs().front()->getNumIntegratedMeasurements(), 1);
}

TEST_F(BagProcessingTest, MergeBags) {
  {
    // NOTE: The time between the pointclouds exceeds the time for which poses
    //       are kept. They can only be used if the bags are merged by time.
    const auto sensor_bag = createBag("sensors");
    const auto odometry_bag = createBag("odometry");
    for (int idx = 0; idx < 3; ++idx) {
      const double time = 100.0 + 20.0 * idx;
      writePose(*odometry_bag, time, time, 1.f);
      writePointcloud(*sensor_bag, time,
                      {{2.05f, 0.05f + static_cast<float>(idx), 0.05f}});
    }
    // NOTE: Static transforms can be recorded at any time.
    writeLidarMount(*createBag("calibration"), 500.0);
  }
  const auto server = createServer(kConfig + kInput);
  ASSERT_TRUE(server);
  ASSERT_TRUE(processBags({getBagPath("sensors"), getBagPath("odometry"),
                           getBagPath("calibration")},
                          *node_, *server));
  for (int idx = 0; idx < 3; ++idx) {
    EXPECT_TRUE(isOccupied(*server, {40, 10 * idx, 0}));
  }
}

TEST_F(BagProcessingTest, ReadCompressedBags) {
  for (const std::string mode : {"message", "file"}) {
    {
      const auto bag = createBag(mode, mode);
      writeLidarMount(*bag, 99.0);
      writePose(*bag, 100.0, 100.0, 0.f);
      writePointcloud(*bag, 100.0, {{2.05f, 0.05f, 0.05f}});
    }
    const auto server = createServer(kConfig + kInput);
    ASSERT_TRUE(server);
    ASSERT_TRUE(processBags({getBagPath(mode)}, *node_, *server)) << mode;
    EXPECT_TRUE(isOccupied(*server, {30, 0, 0})) << mode;
  }
}

TEST_F(BagProcessingTest, RunMapOperationsAtRecordedTime) {
  {
    const auto bag = createBag("bag");
    writeLidarMount(*bag, 99.0);
    writePose(*bag, 100.0, 100.0, 0.f);
    writePose(*bag, 200.0, 100.0, 0.f);
    // Observe that a cell is free many times, before an obstacle appears in it
    for (int idx = 0; idx < 50; ++idx) {
      writePointcloud(*bag, 100.0 + idx, {{4.05f, 0.05f, 0.05f}});
    }
    for (int idx = 50; idx < 60; ++idx) {
      writePointcloud(*bag, 100.0 + idx, {{2.05f, 0.05f, 0.05f}});
    }
  }
  const auto server =
      createServer(kConfig +
                   "map_operations: [{type: threshold_map, once_every: "
                   "{seconds: 0.5}}]\n      " +
                   kInput);
  ASSERT_TRUE(server);
  ASSERT_TRUE(processBags({getBagPath("bag")}, *node_, *server));
  // NOTE: Without regular thresholding, the cell would still be free.
  EXPECT_TRUE(isOccupied(*server, {30, 0, 0}));
}

TEST_F(BagProcessingTest, CreateIdenticalMapsFromSameBag) {
  {
    const auto bag = createBag("bag");
    writeLidarMount(*bag, 99.0);
    std::mt19937 rng(0);  // NOLINT
    std::uniform_real_distribution<FloatingPoint> coordinate(-5.f, 5.f);
    for (int idx = 0; idx < 50; ++idx) {
      const double time = 100.0 + 0.5 * idx;
      writePose(*bag, time, time, 0.02f * static_cast<FloatingPoint>(idx));
      std::vector<Point3D> points;
      for (int point_idx = 0; point_idx < 100; ++point_idx) {
        points.emplace_back(coordinate(rng), coordinate(rng), coordinate(rng));
      }
      writePointcloud(*bag, time, points);
    }
  }
  const auto get_leaves = [&] {
    const auto server = createServer(
        kConfig + "map_operations: [{type: threshold_map}, {type: prune_map}]" +
        "\n      " + kInput);
    EXPECT_TRUE(processBags({getBagPath("bag")}, *node_, *server));
    std::vector<std::tuple<int, int, int, int, FloatingPoint>> leaves;
    server->getMap()->forEachLeaf(
        [&](const OctreeIndex& node_index, FloatingPoint value) {
          leaves.emplace_back(node_index.height, node_index.position.x(),
                              node_index.position.y(), node_index.position.z(),
                              value);
        });
    std::sort(leaves.begin(), leaves.end());
    return leaves;
  };
  const auto leaves = get_leaves();
  EXPECT_GT(leaves.size(), 1000);
  EXPECT_EQ(leaves, get_leaves());
}

TEST_F(BagProcessingTest, RejectBagsThatCannotBeUsed) {
  {
    const auto bag = createBag("without_poses");
    writePointcloud(*bag, 100.0, {{2.05f, 0.05f, 0.05f}});
  }
  std::ofstream(getBagPath("corrupt.mcap")) << "not a bag";

  const auto process = [&](const std::string& input,
                           const std::vector<std::string>& bag_paths) {
    const auto server = createServer(kConfig + input);
    EXPECT_TRUE(server);
    return processBags(bag_paths, *node_, *server);
  };
  const std::string other_topic =
      "inputs: [{type: pointcloud_topic, topic_name: other, "
      "measurement_integrator_names: lidar}]";
  const std::string other_type =
      "inputs: [{type: depth_image_topic, topic_name: points, "
      "measurement_integrator_names: lidar}]";
  const std::string bag = getBagPath("without_poses");
  EXPECT_FALSE(process(kInput, {bag}));
  EXPECT_FALSE(process(other_topic, {bag}));
  EXPECT_FALSE(process(other_type, {bag}));
  EXPECT_FALSE(process("", {bag}));
  EXPECT_FALSE(process(kInput, {}));
  EXPECT_FALSE(process(kInput, {bag, getBagPath("missing")}));
  EXPECT_FALSE(process(kInput, {getBagPath("corrupt.mcap")}));
}
}  // namespace wavemap
