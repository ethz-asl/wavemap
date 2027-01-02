#include "wavemap_rviz_plugin/visuals/voxel_visual.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iterator>
#include <utility>
#include <vector>

#include <wavemap/core/indexing/index_conversions.h>
#include <wavemap/core/utils/profile/profiler_interface.h>

#include "wavemap_rviz_plugin/utils/color_conversions.h"

namespace wavemap::rviz_plugin {
namespace {
// Erase the entries of all blocks that no longer exist in the map
template <typename BlockEntryMapT>
void eraseRemovedBlocks(const HashedWaveletOctree& map,
                        BlockEntryMapT& entries) {
  for (auto it = entries.begin(); it != entries.end();) {
    it = map.hasBlock(it->first) ? std::next(it) : entries.erase(it);
  }
}

FloatingPoint getDistanceToBlock(const HashedWaveletOctree& map,
                                 const Index3D& block_index,
                                 const Point3D& position) {
  const OctreeIndex node_index{map.getTreeHeight(), block_index};
  return convert::nodeIndexToAABB(node_index, map.getMinCellWidth())
      .minDistanceTo(position);
}
}  // namespace

VoxelVisual::VoxelVisual(Ogre::SceneNode& map_node,
                         rviz_common::properties::Property* parent_property)
    : map_node_(map_node),
      visibility_property_(
          "Enable", true,
          "Whether to show the octree as a multi-resolution voxel grid.",
          parent_property, SLOT(redraw()), this),
      cell_selector_(parent_property, [this] { redraw(); }),
      termination_height_property_(
          "Termination height", 0,
          "Controls the resolution at which the map is drawn. Set to 0 to draw "
          "at the maximum available resolution; to 1 to stop at 1/2 of that, "
          "to 2 to stop at 1/4, etc.",
          parent_property, SLOT(terminationHeightUpdateCallback()), this),
      opacity_property_("Alpha", 1.f, "Opacity of the displayed visuals.",
                        parent_property, SLOT(opacityUpdateCallback()), this),
      color_mode_property_("Color mode", color_mode_.toStr().c_str(),
                           "Mode determining the voxel colors.",
                           parent_property, SLOT(colorUpdateCallback()), this),
      flat_color_property_(
          "Flat color", Qt::blue,
          R"(Solid color to use when "Color mode" is set to "Flat".)",
          parent_property, SLOT(colorUpdateCallback()), this),
      frame_rate_properties_("Frame rate", QVariant(),
                             "Properties to control the frame rate.",
                             parent_property),
      num_queued_blocks_property_("Queued updates", 0,
                                  "Number of blocks in the update queue.",
                                  &frame_rate_properties_),
      max_ms_per_frame_property_(
          "Max update time", 20,
          "Limit update time per frame in milliseconds, to maintain "
          "a reasonable frame rate when maps are large.",
          &frame_rate_properties_) {
  for (const auto& name : VoxelColorMode::names) {
    color_mode_property_.addOption(name);
  }
  termination_height_property_.setMin(0);
  opacity_property_.setMin(0.f);
  opacity_property_.setMax(1.f);
  flat_color_property_.hide();
  num_queued_blocks_property_.setReadOnly(true);
  max_ms_per_frame_property_.setMin(0);
}

void VoxelVisual::setMap(const MapBase::ConstPtr& map) {
  ProfilerZoneScoped;
  if (map != map_) {
    map_ = map;
    drawn_blocks_.clear();
    update_queue_.clear();
    last_update_time_ = {};
  }
  cell_selector_.setMap(map_);
  if (!map_ || !visibility_property_.getBool()) {
    return;
  }

  if (const auto* hashed_map =
          dynamic_cast<const HashedWaveletOctree*>(map_.get());
      hashed_map) {
    termination_height_property_.setMax(hashed_map->getTreeHeight() - 1);
    queueChangedBlocks(*hashed_map);
  } else {
    CellGroup& cells = getBlockCells(Index3D::Zero(), 0);
    cells.beginUpdate();
    map_->forEachLeaf([this, &cells](const OctreeIndex& cell_index,
                                     FloatingPoint cell_log_odds) {
      addCell(cell_index, cell_log_odds, cells);
    });
    cells.endUpdate();
  }
}

void VoxelVisual::update(const Ogre::Camera& camera) {
  ProfilerZoneScoped;
  num_queued_blocks_property_.setInt(static_cast<int>(update_queue_.size()));
  const auto* hashed_map = dynamic_cast<const HashedWaveletOctree*>(map_.get());
  if (!hashed_map || !visibility_property_.getBool()) {
    return;
  }

  const Ogre::Vector3 position =
      map_node_.convertWorldToLocalPosition(camera.getDerivedPosition());
  const Point3D camera_position{position.x, position.y, position.z};
  constexpr FloatingPoint kMinCameraMotion = 0.1f;
  if (force_lod_update_ ||
      kMinCameraMotion < (camera_position - last_lod_camera_position_).norm()) {
    updateLevelsOfDetail(*hashed_map, camera_position,
                         camera.getProjectionType() == Ogre::PT_PERSPECTIVE);
    last_lod_camera_position_ = camera_position;
    force_lod_update_ = false;
  }
  processUpdateQueue(*hashed_map, camera_position);
}

void VoxelVisual::redraw() {
  if (visibility_property_.getBool()) {
    last_update_time_ = {};
    setMap(map_);
  } else {
    drawn_blocks_.clear();
    update_queue_.clear();
  }
}

void VoxelVisual::opacityUpdateCallback() {
  material_.setOpacity(opacity_property_.getFloat());
}

void VoxelVisual::colorUpdateCallback() {
  color_mode_ = VoxelColorMode(color_mode_property_.getStdString());
  flat_color_ = flat_color_property_.getOgreColor();
  flat_color_property_.setHidden(color_mode_ != VoxelColorMode::kFlat);
  redraw();
}

void VoxelVisual::queueChangedBlocks(const HashedWaveletOctree& map) {
  ProfilerZoneScoped;
  eraseRemovedBlocks(map, drawn_blocks_);
  eraseRemovedBlocks(map, update_queue_);
  const Timestamp current_time = Time::now();
  map.forEachBlock([this](const Index3D& block_index, const auto& block) {
    if (last_update_time_ <= block.getLastUpdatedStamp()) {
      update_queue_[block_index] = termination_height_property_.getInt();
    }
  });
  last_update_time_ = current_time;
  // Set the queued blocks' termination heights based on their distance
  force_lod_update_ = true;
}

void VoxelVisual::processUpdateQueue(const HashedWaveletOctree& map,
                                     const Point3D& camera_position) {
  ProfilerZoneScoped;
  // Start with blocks that aren't visible yet, followed by the nearest ones
  using Priority = std::pair<bool, FloatingPoint>;
  std::vector<std::pair<Priority, Index3D>> sorted_blocks;
  sorted_blocks.reserve(update_queue_.size());
  for (const auto& [block_index, _] : update_queue_) {
    sorted_blocks.emplace_back(
        Priority{drawn_blocks_.count(block_index),
                 getDistanceToBlock(map, block_index, camera_position)},
        block_index);
  }
  std::sort(
      sorted_blocks.begin(), sorted_blocks.end(),
      [](const auto& lhs, const auto& rhs) { return lhs.first < rhs.first; });

  // Redraw as many blocks as possible in the available time
  const Timestamp end_time =
      Time::now() +
      std::chrono::milliseconds(max_ms_per_frame_property_.getInt());
  for (const auto& [_, block_index] : sorted_blocks) {
    const auto queue_it = update_queue_.find(block_index);
    const IndexElement termination_height = queue_it->second;
    update_queue_.erase(queue_it);
    CellGroup& cells = getBlockCells(block_index, termination_height);
    cells.beginUpdate();
    map.getBlock(block_index)
        ->forEachLeaf(
            block_index,
            [this, &cells](const OctreeIndex& cell_index,
                           FloatingPoint cell_log_odds) {
              addCell(cell_index, cell_log_odds, cells);
            },
            termination_height);
    cells.endUpdate();
    if (end_time < Time::now()) {
      break;
    }
  }
}

void VoxelVisual::updateLevelsOfDetail(const HashedWaveletOctree& map,
                                       const Point3D& camera_position,
                                       bool is_perspective_camera) {
  ProfilerZoneScoped;
  const IndexElement min_height = termination_height_property_.getInt();
  const IndexElement max_height = map.getTreeHeight() - 1;
  map.forEachBlock([&](const Index3D& block_index, const auto& /*block*/) {
    // Lower the resolution of blocks that are far away. Orthographic cameras
    // don't have a meaningful distance, so they show the full resolution.
    // TODO(victorr): Compute the resolution using the camera's projection
    //                matrix and the screen's pixel density, to better
    //                generalize across displays (high/low DPI).
    IndexElement recommended_height = min_height;
    if (is_perspective_camera) {
      constexpr FloatingPoint kFactor = 0.002f;
      const FloatingPoint distance =
          getDistanceToBlock(map, block_index, camera_position);
      recommended_height = std::clamp(
          static_cast<IndexElement>(std::floor(
              std::log2(1.f + kFactor * distance / map.getMinCellWidth()))),
          min_height, max_height);
    }

    // Update the queue. Blocks that are already drawn are only redrawn if their
    // resolution is too low, or more than one level too high.
    if (const auto queue_it = update_queue_.find(block_index);
        queue_it != update_queue_.end()) {
      queue_it->second = recommended_height;
    } else if (const auto drawn_it = drawn_blocks_.find(block_index);
               drawn_it != drawn_blocks_.end()) {
      const IndexElement drawn_height = drawn_it->second.termination_height;
      if (drawn_height < min_height || drawn_height < recommended_height - 1 ||
          recommended_height < drawn_height) {
        update_queue_[block_index] = recommended_height;
      }
    }
  });
}

CellGroup& VoxelVisual::getBlockCells(const Index3D& block_index,
                                      IndexElement termination_height) {
  auto it = drawn_blocks_.find(block_index);
  if (it == drawn_blocks_.end()) {
    it = drawn_blocks_
             .emplace(block_index, DrawnBlock{CellGroup{map_node_, material_},
                                              termination_height})
             .first;
  }
  it->second.termination_height = termination_height;
  return it->second.cells;
}

void VoxelVisual::addCell(const OctreeIndex& cell_index,
                          FloatingPoint cell_log_odds, CellGroup& cells) {
  if (!cell_selector_.shouldBeDrawn(cell_index, cell_log_odds)) {
    return;
  }
  const FloatingPoint min_cell_width = map_->getMinCellWidth();
  const Point3D center =
      convert::nodeIndexToCenterPoint(cell_index, min_cell_width);
  const FloatingPoint cell_width =
      convert::heightToCellWidth(min_cell_width, cell_index.height);
  cells.addCell(center, Vector3D::Constant(cell_width),
                getCellColor(center, cell_log_odds));
}

Ogre::ColourValue VoxelVisual::getCellColor(const Point3D& cell_center,
                                            FloatingPoint cell_log_odds) const {
  switch (color_mode_) {
    case VoxelColorMode::kFlat:
      return flat_color_;
    case VoxelColorMode::kProbability:
      return logOddsToColor(cell_log_odds);
    case VoxelColorMode::kHeight:
    default:
      return positionToColor(cell_center);
  }
}
}  // namespace wavemap::rviz_plugin
