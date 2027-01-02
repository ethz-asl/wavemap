#include "wavemap_ros/map_operations/publish_pointcloud_operation.h"

#include <cmath>
#include <string>
#include <utility>
#include <vector>

#include <wavemap/core/data_structure/pointcloud.h>
#include <wavemap/core/indexing/index_conversions.h>
#include <wavemap/core/map/hashed_chunked_wavelet_octree.h>
#include <wavemap/core/map/hashed_wavelet_octree.h>
#include <wavemap/core/utils/iterate/grid_iterator.h>
#include <wavemap/core/utils/profile/profiler_interface.h>
#include <wavemap/core/utils/time/map_time.h>
#include <wavemap_ros_conversions/sensor_msg_conversions.h>

namespace wavemap {
DECLARE_CONFIG_MEMBERS(PublishPointcloudOperationConfig,
                       once_every,
                       occupancy_threshold_log_odds,
                       only_publish_changed_blocks,
                       topic);

bool PublishPointcloudOperationConfig::isValid(bool verbose) const {
  bool all_valid = true;

  all_valid &= IS_PARAM_GT(once_every, 0.f, verbose);
  all_valid &=
      IS_PARAM_FALSE(std::isnan(occupancy_threshold_log_odds), verbose);
  all_valid &= IS_PARAM_NE(topic, "", verbose);

  return all_valid;
}

PublishPointcloudOperation::PublishPointcloudOperation(
    const PublishPointcloudOperationConfig& config,
    rclcpp::Node::SharedPtr node, MapBase::Ptr occupancy_map,
    std::string world_frame)
    : MapOperationBase(std::move(occupancy_map)),
      config_(config.checkValid()),
      node_(std::move(node)),
      world_frame_(std::move(world_frame)),
      pointcloud_pub_(node_->create_publisher<sensor_msgs::msg::PointCloud2>(
          config_.topic, 10)) {}

void PublishPointcloudOperation::run(bool force_run) {
  const Timestamp current_time = getMapTime();
  if (force_run ||
      config_.once_every <
          time::to_seconds<FloatingPoint>(current_time - last_run_timestamp_)) {
    publishPointcloud(config_.only_publish_changed_blocks ? last_run_timestamp_
                                                          : Timestamp::min());
    last_run_timestamp_ = current_time;
  }
}

void PublishPointcloudOperation::publishPointcloud(Timestamp changed_since) {
  ProfilerZoneScoped;
  std::vector<Point3D> obstacle_points;
  const auto add_leaf = [&, min_cell_width = occupancy_map_->getMinCellWidth()](
                            const OctreeIndex& node_index,
                            FloatingPoint log_odds) {
    if (log_odds <= config_.occupancy_threshold_log_odds) {
      return;
    }
    // Add one point for each of the highest resolution cells in the leaf
    for (const Index3D& index :
         Grid(convert::nodeIndexToMinCornerIndex(node_index),
              convert::nodeIndexToMaxCornerIndex(node_index))) {
      obstacle_points.emplace_back(
          convert::indexToCenterPoint(index, min_cell_width));
    }
  };
  const auto add_changed_block = [&](const Index3D& block_index,
                                     const auto& block) {
    if (changed_since <= block.getLastUpdatedStamp()) {
      block.forEachLeaf(block_index, add_leaf);
    }
  };

  if (const auto* hashed_wavelet_octree =
          dynamic_cast<const HashedWaveletOctree*>(occupancy_map_.get());
      hashed_wavelet_octree) {
    hashed_wavelet_octree->forEachBlock(add_changed_block);
  } else if (const auto* hashed_chunked_wavelet_octree =
                 dynamic_cast<const HashedChunkedWaveletOctree*>(
                     occupancy_map_.get());
             hashed_chunked_wavelet_octree) {
    hashed_chunked_wavelet_octree->forEachBlock(add_changed_block);
  } else {
    occupancy_map_->forEachLeaf(add_leaf);
  }

  pointcloud_pub_->publish(convert::pointcloudToRosMsg(
      Pointcloud<>(obstacle_points), world_frame_, node_->now()));
}
}  // namespace wavemap
