#include "wavemap_ros_conversions/map_msg_conversions.h"

#include <algorithm>
#include <memory>
#include <string>
#include <unordered_set>
#include <vector>

#include <wavemap/core/indexing/index_hashes.h>
#include <wavemap/core/utils/logging.h>
#include <wavemap/core/utils/print/eigen.h>
#include <wavemap/core/utils/profile/profiler_interface.h>

namespace wavemap::convert {
namespace {
constexpr int kNumDetailsPerNode =
    HaarCoefficients<FloatingPoint, MapBase::kDim>::kNumDetailCoefficients;

wavemap_msgs::msg::Index3D index3DToMsg(const Index3D& index) {
  wavemap_msgs::msg::Index3D msg;
  msg.x = index.x();
  msg.y = index.y();
  msg.z = index.z();
  return msg;
}

Index3D msgToIndex3D(const wavemap_msgs::msg::Index3D& msg) {
  return {msg.x, msg.y, msg.z};
}

// Serialize the metadata that all map types have in common
template <typename MapT, typename MapMsgT>
void metadataToRosMsg(const MapT& map, MapMsgT& msg) {
  msg.min_cell_width = map.getMinCellWidth();
  msg.min_log_odds = map.getMinLogOdds();
  msg.max_log_odds = map.getMaxLogOdds();

  msg.allocated_block_indices.reserve(map.getHashMap().size());
  map.forEachBlock([&msg](const Index3D& block_index, const auto& /*block*/) {
    msg.allocated_block_indices.emplace_back(index3DToMsg(block_index));
  });
}

// Get a map that can be updated with the message's blocks: the existing map
// without the blocks that should no longer exist, or otherwise a new map
template <typename MapT, typename MapMsgT>
void prepareMapForUpdate(const typename MapT::Config& config,
                         const MapMsgT& msg, std::shared_ptr<MapT>& map) {
  if (!map || map->getConfig() != config) {
    map = std::make_shared<MapT>(config);
    return;
  }
  std::unordered_set<Index3D, Index3DHash> allocated_blocks;
  for (const auto& block_index_msg : msg.allocated_block_indices) {
    allocated_blocks.emplace(msgToIndex3D(block_index_msg));
  }
  map->eraseBlockIf(
      [&allocated_blocks](const Index3D& block_index, const auto& /*block*/) {
        return !allocated_blocks.count(block_index);
      });
}

// Serialize a node and its descendants, in depth-first order
// NOTE: We don't skip the children of nodes whose average is saturated, as they
//       can still contain an obstacle.
template <typename NodeT>
void nodeToRosMsg(const NodeT& node,
                  wavemap_msgs::msg::HashedWaveletOctreeBlock& msg) {
  msg.detail_coefficients.insert(msg.detail_coefficients.end(),
                                 node.data().cbegin(), node.data().cend());

  const size_t node_idx = msg.allocated_children_bitsets.size();
  msg.allocated_children_bitsets.emplace_back(0);
  for (int child_idx = 0; child_idx < OctreeIndex::kNumChildren; ++child_idx) {
    if (const auto child = node.getChild(child_idx); child) {
      msg.allocated_children_bitsets[node_idx] |= 1 << child_idx;
      nodeToRosMsg(*child, msg);
    }
  }
}

// Deserialize a node and its descendants, starting at the given node in the msg
// Returns false if the message's nodes don't describe a valid tree. Otherwise,
// node_idx is set to the index of the first node after the descendants.
bool rosMsgToNode(const wavemap_msgs::msg::HashedWaveletOctreeBlock& msg,
                  IndexElement height, size_t& node_idx,
                  HashedWaveletOctreeBlock::OctreeType::NodeType& node) {
  // Nodes at height 1 describe the map's smallest cells
  if (msg.allocated_children_bitsets.size() <= node_idx || height < 1) {
    return false;
  }
  std::copy_n(msg.detail_coefficients.cbegin() + node_idx * kNumDetailsPerNode,
              kNumDetailsPerNode, node.data().begin());

  const uint8_t allocated_children_bitset =
      msg.allocated_children_bitsets[node_idx];
  ++node_idx;
  for (int child_idx = 0; child_idx < OctreeIndex::kNumChildren; ++child_idx) {
    if (allocated_children_bitset & (1 << child_idx) &&
        !rosMsgToNode(msg, height - 1, node_idx,
                      node.getOrAllocateChild(child_idx))) {
      return false;
    }
  }
  return true;
}

template <typename BlockT>
void blockToRosMsg(const BlockT& block,
                   wavemap_msgs::msg::HashedWaveletOctreeBlock& msg) {
  ProfilerZoneScoped;
  msg.root_node_scale_coefficient = block.getRootScale();
  nodeToRosMsg(block.getRootNode(), msg);
}

bool rosMsgToBlock(const wavemap_msgs::msg::HashedWaveletOctreeBlock& msg,
                   IndexElement tree_height, HashedWaveletOctreeBlock& block) {
  const size_t num_nodes = msg.allocated_children_bitsets.size();
  if (msg.detail_coefficients.size() != num_nodes * kNumDetailsPerNode) {
    return false;
  }
  block.getRootScale() = msg.root_node_scale_coefficient;
  size_t node_idx = 0;
  return rosMsgToNode(msg, tree_height, node_idx, block.getRootNode()) &&
         node_idx == num_nodes;
}

template <typename HashedOctreeT>
void hashedOctreeToRosMsg(
    const HashedOctreeT& map,
    const std::optional<std::vector<Index3D>>& include_blocks,
    const std::shared_ptr<ThreadPool>& thread_pool,
    wavemap_msgs::msg::HashedWaveletOctree& msg) {
  ProfilerZoneScoped;
  metadataToRosMsg(map, msg);
  msg.tree_height = map.getTreeHeight();

  // Find the blocks to serialize
  std::vector<const typename HashedOctreeT::Block*> blocks;
  const auto add_block = [&msg, &blocks](const Index3D& block_index,
                                         const auto& block) {
    msg.blocks.emplace_back().block_index = index3DToMsg(block_index);
    blocks.emplace_back(&block);
  };
  if (include_blocks) {
    for (const Index3D& block_index : include_blocks.value()) {
      if (const auto* block = map.getBlock(block_index); block) {
        add_block(block_index, *block);
      }
    }
  } else {
    map.forEachBlock(add_block);
  }

  // Serialize them
  for (size_t block_idx = 0; block_idx < blocks.size(); ++block_idx) {
    const auto& block = *blocks[block_idx];
    auto& block_msg = msg.blocks[block_idx];
    if (thread_pool) {
      thread_pool->add_task(
          [&block, &block_msg]() { blockToRosMsg(block, block_msg); });
    } else {
      blockToRosMsg(block, block_msg);
    }
  }
  if (thread_pool) {
    thread_pool->wait_all();
  }
}
}  // namespace

bool mapToRosMsg(const MapBase& map, const std::string& frame_id,
                 const builtin_interfaces::msg::Time& stamp,
                 wavemap_msgs::msg::Map& msg) {
  msg = wavemap_msgs::msg::Map{};
  msg.header.stamp = stamp;
  msg.header.frame_id = frame_id;

  if (const auto* hashed_blocks = dynamic_cast<const HashedBlocks*>(&map);
      hashed_blocks) {
    mapToRosMsg(*hashed_blocks, msg.hashed_blocks.emplace_back());
    return true;
  }
  if (const auto* hashed_wavelet_octree =
          dynamic_cast<const HashedWaveletOctree*>(&map);
      hashed_wavelet_octree) {
    mapToRosMsg(*hashed_wavelet_octree,
                msg.hashed_wavelet_octree.emplace_back());
    return true;
  }
  if (const auto* hashed_chunked_wavelet_octree =
          dynamic_cast<const HashedChunkedWaveletOctree*>(&map);
      hashed_chunked_wavelet_octree) {
    mapToRosMsg(*hashed_chunked_wavelet_octree,
                msg.hashed_wavelet_octree.emplace_back());
    return true;
  }

  WAVEMAP_LOG(Warning) << "Could not serialize map to ROS message. "
                          "The map's type is not supported.";
  return false;
}

bool rosMsgToMap(const wavemap_msgs::msg::Map& msg, MapBase::Ptr& map) {
  ProfilerZoneScoped;
  const auto update_map = [&map](const auto& map_msg, auto typed_map) {
    const bool success = rosMsgToMap(map_msg, typed_map);
    if (typed_map) {
      map = typed_map;
    }
    return success;
  };

  if (msg.hashed_blocks.size() + msg.hashed_wavelet_octree.size() != 1) {
    WAVEMAP_LOG(Error) << "Ignoring map message that does not contain exactly "
                          "one map.";
    return false;
  }
  if (!msg.hashed_blocks.empty()) {
    return update_map(msg.hashed_blocks.front(),
                      std::dynamic_pointer_cast<HashedBlocks>(map));
  }
  return update_map(msg.hashed_wavelet_octree.front(),
                    std::dynamic_pointer_cast<HashedWaveletOctree>(map));
}

void mapToRosMsg(const HashedBlocks& map,
                 wavemap_msgs::msg::HashedBlocks& msg) {
  ProfilerZoneScoped;
  metadataToRosMsg(map, msg);
  map.forEachBlock([&msg](const Index3D& block_index, const auto& block) {
    auto& block_msg = msg.blocks.emplace_back();
    block_msg.block_index = index3DToMsg(block_index);
    block_msg.values.assign(block.data().cbegin(), block.data().cend());
  });
}

bool rosMsgToMap(const wavemap_msgs::msg::HashedBlocks& msg,
                 HashedBlocks::Ptr& map) {
  ProfilerZoneScoped;
  const MapBaseConfig config{msg.min_cell_width, msg.min_log_odds,
                             msg.max_log_odds};
  if (!config.isValid(/*verbose=*/true)) {
    WAVEMAP_LOG(Error) << "Ignoring map message with invalid map settings.";
    return false;
  }
  prepareMapForUpdate(config, msg, map);

  bool all_blocks_valid = true;
  for (const auto& block_msg : msg.blocks) {
    const Index3D block_index = msgToIndex3D(block_msg.block_index);
    if (block_msg.values.size() != HashedBlocks::Block::kCellsPerBlock) {
      WAVEMAP_LOG(Error) << "Dropping malformed map block at index "
                         << print::eigen::oneLine(block_index) << ".";
      map->eraseBlock(block_index);
      all_blocks_valid = false;
      continue;
    }
    auto& block = map->getOrAllocateBlock(block_index);
    std::copy(block_msg.values.cbegin(), block_msg.values.cend(),
              block.data().begin());
  }
  return all_blocks_valid;
}

void mapToRosMsg(const HashedWaveletOctree& map,
                 wavemap_msgs::msg::HashedWaveletOctree& msg,
                 const std::optional<std::vector<Index3D>>& include_blocks,
                 const std::shared_ptr<ThreadPool>& thread_pool) {
  hashedOctreeToRosMsg(map, include_blocks, thread_pool, msg);
}

void mapToRosMsg(const HashedChunkedWaveletOctree& map,
                 wavemap_msgs::msg::HashedWaveletOctree& msg,
                 const std::optional<std::vector<Index3D>>& include_blocks,
                 const std::shared_ptr<ThreadPool>& thread_pool) {
  hashedOctreeToRosMsg(map, include_blocks, thread_pool, msg);
}

bool rosMsgToMap(const wavemap_msgs::msg::HashedWaveletOctree& msg,
                 HashedWaveletOctree::Ptr& map) {
  ProfilerZoneScoped;
  HashedWaveletOctreeConfig config;
  config.min_cell_width = msg.min_cell_width;
  config.min_log_odds = msg.min_log_odds;
  config.max_log_odds = msg.max_log_odds;
  config.tree_height = msg.tree_height;
  if (!config.isValid(/*verbose=*/true)) {
    WAVEMAP_LOG(Error) << "Ignoring map message with invalid map settings.";
    return false;
  }
  prepareMapForUpdate(config, msg, map);

  bool all_blocks_valid = true;
  for (const auto& block_msg : msg.blocks) {
    const Index3D block_index = msgToIndex3D(block_msg.block_index);
    map->eraseBlock(block_index);
    if (!rosMsgToBlock(block_msg, config.tree_height,
                       map->getOrAllocateBlock(block_index))) {
      WAVEMAP_LOG(Error) << "Dropping malformed map block at index "
                         << print::eigen::oneLine(block_index) << ".";
      map->eraseBlock(block_index);
      all_blocks_valid = false;
    }
  }
  return all_blocks_valid;
}
}  // namespace wavemap::convert
