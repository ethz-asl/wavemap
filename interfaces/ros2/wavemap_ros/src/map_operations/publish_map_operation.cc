#include "wavemap_ros/map_operations/publish_map_operation.h"

#include <algorithm>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <wavemap/core/map/hashed_chunked_wavelet_octree.h>
#include <wavemap/core/map/hashed_wavelet_octree.h>
#include <wavemap/core/utils/profile/profiler_interface.h>
#include <wavemap/core/utils/time/map_time.h>
#include <wavemap_ros_conversions/map_msg_conversions.h>

namespace wavemap {
DECLARE_CONFIG_MEMBERS(PublishMapOperationConfig,
                       once_every,
                       max_num_blocks_per_msg,
                       topic);

bool PublishMapOperationConfig::isValid(bool verbose) const {
  bool all_valid = true;

  all_valid &= IS_PARAM_GT(once_every, 0.f, verbose);
  all_valid &= IS_PARAM_GT(max_num_blocks_per_msg, 0, verbose);
  all_valid &= IS_PARAM_NE(topic, "", verbose);

  return all_valid;
}

PublishMapOperation::PublishMapOperation(
    const PublishMapOperationConfig& config, rclcpp::Node::SharedPtr node,
    MapBase::Ptr occupancy_map, std::shared_ptr<ThreadPool> thread_pool,
    std::string world_frame)
    : MapOperationBase(std::move(occupancy_map)),
      config_(config.checkValid()),
      node_(std::move(node)),
      thread_pool_(std::move(thread_pool)),
      world_frame_(std::move(world_frame)) {
  // NOTE: Subscribers that miss a message keep outdated blocks until these
  //       change again. The queue must therefore fit all messages that are
  //       needed to publish a large map at once.
  constexpr size_t kQueueLength = 100;
  map_pub_ = node_->create_publisher<wavemap_msgs::msg::Map>(config_.topic,
                                                             kQueueLength);
  republish_whole_map_srv_ = node_->create_service<std_srvs::srv::Empty>(
      config_.topic + "_request_full",
      [this](const std_srvs::srv::Empty::Request::SharedPtr /*request*/,
             std_srvs::srv::Empty::Response::SharedPtr /*response*/) {
        publishMap(Timestamp::min());
      });
}

void PublishMapOperation::run(bool force_run) {
  const Timestamp current_time = getMapTime();
  if (force_run ||
      config_.once_every <
          time::to_seconds<FloatingPoint>(current_time - last_run_timestamp_)) {
    publishMap(last_run_timestamp_);
    last_run_timestamp_ = current_time;
  }
}

void PublishMapOperation::publishMap(Timestamp changed_since) {
  ProfilerZoneScoped;
  if (auto* hashed_wavelet_octree =
          dynamic_cast<HashedWaveletOctree*>(occupancy_map_.get());
      hashed_wavelet_octree) {
    publishHashedMap(*hashed_wavelet_octree, changed_since);
  } else if (auto* hashed_chunked_wavelet_octree =
                 dynamic_cast<HashedChunkedWaveletOctree*>(
                     occupancy_map_.get());
             hashed_chunked_wavelet_octree) {
    publishHashedMap(*hashed_chunked_wavelet_octree, changed_since);
  } else {
    occupancy_map_->threshold();
    wavemap_msgs::msg::Map msg;
    if (convert::mapToRosMsg(*occupancy_map_, world_frame_, node_->now(),
                             msg)) {
      map_pub_->publish(msg);
    }
  }
}

template <typename HashedMapT>
void PublishMapOperation::publishHashedMap(HashedMapT& hashed_map,
                                           Timestamp changed_since) {
  std::vector<Index3D> changed_blocks;
  hashed_map.forEachBlock([&](const Index3D& block_index, auto& block) {
    if (changed_since <= block.getLastUpdatedStamp()) {
      block.threshold();
      changed_blocks.emplace_back(block_index);
    }
  });

  wavemap_msgs::msg::Map msg;
  msg.header.frame_id = world_frame_;
  msg.header.stamp = node_->now();

  // NOTE: We always publish at least one message. Each message lists all blocks
  //       in the map, which tells subscribers which ones were removed.
  auto block_it = changed_blocks.cbegin();
  do {
    const auto block_end_it =
        block_it + std::min<std::ptrdiff_t>(config_.max_num_blocks_per_msg,
                                            changed_blocks.cend() - block_it);
    msg.hashed_wavelet_octree.clear();
    convert::mapToRosMsg(hashed_map, msg.hashed_wavelet_octree.emplace_back(),
                         std::vector<Index3D>(block_it, block_end_it),
                         thread_pool_);
    map_pub_->publish(msg);
    block_it = block_end_it;
  } while (block_it != changed_blocks.cend());
}
}  // namespace wavemap
