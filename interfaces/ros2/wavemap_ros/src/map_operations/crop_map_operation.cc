#include "wavemap_ros/map_operations/crop_map_operation.h"

#include <memory>
#include <string>
#include <utility>

#include <wavemap/core/indexing/index_conversions.h>
#include <wavemap/core/map/hashed_blocks.h>
#include <wavemap/core/map/hashed_chunked_wavelet_octree.h>
#include <wavemap/core/map/hashed_wavelet_octree.h>
#include <wavemap/core/utils/logging.h>
#include <wavemap/core/utils/profile/profiler_interface.h>
#include <wavemap/core/utils/time/map_time.h>

namespace wavemap {
DECLARE_CONFIG_MEMBERS(CropMapOperationConfig,
                       once_every,
                       body_frame,
                       remove_blocks_beyond_distance);

bool CropMapOperationConfig::isValid(bool verbose) const {
  bool all_valid = true;

  all_valid &= IS_PARAM_GT(once_every, 0.f, verbose);
  all_valid &= IS_PARAM_NE(body_frame, "", verbose);
  all_valid &= IS_PARAM_GT(remove_blocks_beyond_distance, 0.f, verbose);

  return all_valid;
}

CropMapOperation::CropMapOperation(
    const CropMapOperationConfig& config, MapBase::Ptr occupancy_map,
    std::shared_ptr<const TfTransformer> transformer, std::string world_frame)
    : MapOperationBase(std::move(occupancy_map)),
      config_(config.checkValid()),
      transformer_(std::move(transformer)),
      world_frame_(std::move(world_frame)) {}

void CropMapOperation::run(bool force_run) {
  ProfilerZoneScoped;
  const Timestamp current_time = getMapTime();
  if (!force_run &&
      time::to_seconds<FloatingPoint>(current_time - last_run_timestamp_) <=
          config_.once_every) {
    return;
  }
  last_run_timestamp_ = current_time;

  if (occupancy_map_->empty()) {
    return;
  }

  // NOTE: We use the latest pose, since the pose at the current time is usually
  //       not available yet.
  const auto T_W_B =
      transformer_->lookupLatestTransform(world_frame_, config_.body_frame);
  if (!T_W_B) {
    WAVEMAP_LOG(Warning) << "Could not crop map. The pose of body_frame \""
                         << config_.body_frame << "\" in world_frame \""
                         << world_frame_ << "\" is not available.";
    return;
  }

  const auto erase_distant_blocks = [&](auto& map, IndexElement block_height) {
    map.eraseBlockIf(
        [&, block_height](const Index3D& block_index, const auto& /*block*/) {
          const auto block_aabb = convert::nodeIndexToAABB(
              OctreeIndex{block_height, block_index}, map.getMinCellWidth());
          return config_.remove_blocks_beyond_distance <
                 block_aabb.minDistanceTo(T_W_B->getPosition());
        });
  };
  if (auto* hashed_wavelet_octree =
          dynamic_cast<HashedWaveletOctree*>(occupancy_map_.get());
      hashed_wavelet_octree) {
    erase_distant_blocks(*hashed_wavelet_octree,
                         hashed_wavelet_octree->getTreeHeight());
  } else if (auto* hashed_chunked_wavelet_octree =
                 dynamic_cast<HashedChunkedWaveletOctree*>(
                     occupancy_map_.get());
             hashed_chunked_wavelet_octree) {
    erase_distant_blocks(*hashed_chunked_wavelet_octree,
                         hashed_chunked_wavelet_octree->getTreeHeight());
  } else if (auto* hashed_blocks =
                 dynamic_cast<HashedBlocks*>(occupancy_map_.get());
             hashed_blocks) {
    erase_distant_blocks(*hashed_blocks, HashedBlocks::kCellsPerSideLog2);
  } else {
    WAVEMAP_LOG(Warning) << "Could not crop map. Cropping is only supported "
                            "for hash-based map data structures.";
  }
}
}  // namespace wavemap
