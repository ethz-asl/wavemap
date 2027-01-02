#ifndef WAVEMAP_ROS_ROS_SERVER_H_
#define WAVEMAP_ROS_ROS_SERVER_H_

#include <algorithm>
#include <filesystem>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <wavemap/core/common.h>
#include <wavemap/core/config/config_base.h>
#include <wavemap/core/map/map_base.h>
#include <wavemap/core/utils/thread_pool.h>
#include <wavemap/pipeline/pipeline.h>
#include <wavemap_msgs/srv/file_path.hpp>

#include "wavemap_ros/inputs/ros_input_base.h"
#include "wavemap_ros/utils/ros_logging_level.h"
#include "wavemap_ros/utils/tf_transformer.h"

namespace wavemap {
/**
 * Config struct for wavemap's ROS server.
 */
struct RosServerConfig : ConfigBase<RosServerConfig, 4, RosLoggingLevel> {
  //! Name of the coordinate frame in which to store the map.
  //! Will be used as the frame_id for ROS TF lookups.
  std::string world_frame = "odom";
  //! Minimum severity level for messages to be logged. Takes precedence over
  //! the `--log-level` command line argument.
  RosLoggingLevel logging_level = RosLoggingLevel::kInfo;
  //! Maximum number of threads to use.
  //! Defaults to the number of threads supported by the CPU.
  int num_threads =
      std::max(1, static_cast<int>(std::thread::hardware_concurrency()));
  //! Whether or not to allow resetting the map through the reset_map service.
  bool allow_reset_map_service = false;

  static MemberMap memberMap;

  bool isValid(bool verbose) const override;
};

/**
 * Builds a map from the measurements it receives through ROS, and shares it
 * with other nodes.
 * @note All callbacks must run in the same thread, for example by adding the
 *       node to a single-threaded executor.
 */
class RosServer {
 public:
  /**
   * Create a server.
   * @param node The ROS node to use.
   * @param params The server's configuration, usually loaded from a YAML file
   *               with convert::yamlFileToParams.
   * @param listen_to_tf Whether to subscribe to /tf and /tf_static. If false,
   *                     transforms must be added through getTransformer().
   * @return A nullptr if any part of the configuration is invalid.
   */
  static std::unique_ptr<RosServer> create(rclcpp::Node::SharedPtr node,
                                           const param::Map& params,
                                           bool listen_to_tf = true);

  // Not copyable, since the service callbacks capture a pointer to the server
  RosServer(const RosServer&) = delete;
  RosServer& operator=(const RosServer&) = delete;

  //! Get the current map.
  //! @note Loading a map from a file replaces the map object. Therefore, do not
  //!       store the returned pointer.
  MapBase::Ptr getMap() { return occupancy_map_; }
  MapBase::ConstPtr getMap() const { return occupancy_map_; }

  Pipeline& getPipeline() { return *pipeline_; }
  TfTransformer& getTransformer() { return *transformer_; }
  const std::vector<std::unique_ptr<RosInputBase>>& getInputs() {
    return inputs_;
  }

  bool saveMap(const std::filesystem::path& file_path) const;
  //! Replace the map with one from a file, and continue mapping into it.
  //! Returns false and keeps the current map if the file could not be read or
  //! its map type differs from the type the server is configured to use.
  bool loadMap(const std::filesystem::path& file_path);

 private:
  RosServer(rclcpp::Node::SharedPtr node, const RosServerConfig& config,
            const param::Map& params, MapBase::Ptr occupancy_map,
            bool listen_to_tf);

  const rclcpp::Node::SharedPtr node_;
  const RosServerConfig config_;
  // NOTE: The params are kept to recreate the map and integrators when loading
  //       a map from a file.
  const param::Map params_;

  MapBase::Ptr occupancy_map_;
  const std::shared_ptr<ThreadPool> thread_pool_;
  const std::shared_ptr<TfTransformer> transformer_;
  const std::shared_ptr<Pipeline> pipeline_;
  std::vector<std::unique_ptr<RosInputBase>> inputs_;

  // Methods to set up the server. Return false if the params are invalid.
  bool addOperations();
  bool addIntegrators();
  bool addInputs();

  // ROS services
  void advertiseServices();
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_map_srv_;
  rclcpp::Service<wavemap_msgs::srv::FilePath>::SharedPtr save_map_srv_;
  rclcpp::Service<wavemap_msgs::srv::FilePath>::SharedPtr load_map_srv_;
};
}  // namespace wavemap

#endif  // WAVEMAP_ROS_ROS_SERVER_H_
