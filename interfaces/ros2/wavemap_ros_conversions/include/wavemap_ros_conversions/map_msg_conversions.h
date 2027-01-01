#ifndef WAVEMAP_ROS_CONVERSIONS_MAP_MSG_CONVERSIONS_H_
#define WAVEMAP_ROS_CONVERSIONS_MAP_MSG_CONVERSIONS_H_

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <builtin_interfaces/msg/time.hpp>
#include <wavemap/core/map/hashed_blocks.h>
#include <wavemap/core/map/hashed_chunked_wavelet_octree.h>
#include <wavemap/core/map/hashed_wavelet_octree.h>
#include <wavemap/core/map/map_base.h>
#include <wavemap/core/utils/thread_pool.h>
#include <wavemap_msgs/msg/map.hpp>

namespace wavemap::convert {
/**
 * Serialize a map to a ROS message.
 * @return False if the map's type is not supported. The supported types are
 *         HashedBlocks, HashedWaveletOctree and HashedChunkedWaveletOctree.
 */
bool mapToRosMsg(const MapBase& map, const std::string& frame_id,
                 const builtin_interfaces::msg::Time& stamp,
                 wavemap_msgs::msg::Map& msg);

/**
 * Update a map based on a message. The map is replaced by a new one if it
 * doesn't exist yet or if its type or settings don't match the message.
 * @return False if the message is invalid. Malformed blocks are dropped from
 *         the map, while the message's remaining blocks are still loaded.
 * @note Maps of type HashedChunkedWaveletOctree are received as
 *       HashedWaveletOctrees.
 */
bool rosMsgToMap(const wavemap_msgs::msg::Map& msg, MapBase::Ptr& map);

void mapToRosMsg(const HashedBlocks& map, wavemap_msgs::msg::HashedBlocks& msg);
bool rosMsgToMap(const wavemap_msgs::msg::HashedBlocks& msg,
                 HashedBlocks::Ptr& map);

/**
 * Serialize a hashed octree, or only some of its blocks.
 * @param include_blocks Indices of the blocks to serialize. Indices of blocks
 *                       that don't exist are ignored. Defaults to all blocks.
 * @param thread_pool If set, its threads are used to serialize the blocks.
 */
void mapToRosMsg(
    const HashedWaveletOctree& map, wavemap_msgs::msg::HashedWaveletOctree& msg,
    const std::optional<std::vector<Index3D>>& include_blocks = std::nullopt,
    const std::shared_ptr<ThreadPool>& thread_pool = nullptr);
void mapToRosMsg(
    const HashedChunkedWaveletOctree& map,
    wavemap_msgs::msg::HashedWaveletOctree& msg,
    const std::optional<std::vector<Index3D>>& include_blocks = std::nullopt,
    const std::shared_ptr<ThreadPool>& thread_pool = nullptr);
bool rosMsgToMap(const wavemap_msgs::msg::HashedWaveletOctree& msg,
                 HashedWaveletOctree::Ptr& map);
}  // namespace wavemap::convert

#endif  // WAVEMAP_ROS_CONVERSIONS_MAP_MSG_CONVERSIONS_H_
