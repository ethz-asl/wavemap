#ifndef WAVEMAP_ROS_MAP_OPERATIONS_PUBLISH_MAP_OPERATION_H_
#define WAVEMAP_ROS_MAP_OPERATIONS_PUBLISH_MAP_OPERATION_H_

#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/empty.hpp>
#include <wavemap/core/config/config_base.h>
#include <wavemap/core/map/map_base.h>
#include <wavemap/core/utils/thread_pool.h>
#include <wavemap/core/utils/time/time.h>
#include <wavemap/pipeline/map_operations/map_operation_base.h>
#include <wavemap_msgs/msg/map.hpp>

namespace wavemap {
/**
 * Config struct for map publishing operations.
 */
struct PublishMapOperationConfig
    : public ConfigBase<PublishMapOperationConfig, 3> {
  //! Time period controlling how often the map is published.
  Seconds<FloatingPoint> once_every = 2.f;

  //! Maximum number of blocks to transmit per wavemap map message.
  //! Used to control the maximum message size. Only works in combination with
  //! hash-based map data structures.
  int max_num_blocks_per_msg = 1000;

  //! Name of the topic the map will be published on.
  //! Note that the name of the service to request full map retransmissions will
  //! be the name of this topic suffixed with "_request_full".
  std::string topic = "~/map";

  static MemberMap memberMap;

  bool isValid(bool verbose) const override;
};

/**
 * Publishes the map. For hashed octrees, only the blocks that changed since the
 * last time are published, split over multiple messages if needed.
 */
class PublishMapOperation : public MapOperationBase {
 public:
  PublishMapOperation(const PublishMapOperationConfig& config,
                      rclcpp::Node::SharedPtr node, MapBase::Ptr occupancy_map,
                      std::shared_ptr<ThreadPool> thread_pool,
                      std::string world_frame);

  // Not copyable, since the service callback captures a pointer to the
  // operation
  PublishMapOperation(const PublishMapOperation&) = delete;
  PublishMapOperation& operator=(const PublishMapOperation&) = delete;

  void run(bool force_run) override;

 private:
  const PublishMapOperationConfig config_;
  const rclcpp::Node::SharedPtr node_;
  const std::shared_ptr<ThreadPool> thread_pool_;
  const std::string world_frame_;
  Timestamp last_run_timestamp_;

  rclcpp::Publisher<wavemap_msgs::msg::Map>::SharedPtr map_pub_;
  rclcpp::Service<std_srvs::srv::Empty>::SharedPtr republish_whole_map_srv_;

  //! Publish everything that changed after the given time.
  void publishMap(Timestamp changed_since);
  template <typename HashedMapT>
  void publishHashedMap(HashedMapT& hashed_map, Timestamp changed_since);
};
}  // namespace wavemap

#endif  // WAVEMAP_ROS_MAP_OPERATIONS_PUBLISH_MAP_OPERATION_H_
