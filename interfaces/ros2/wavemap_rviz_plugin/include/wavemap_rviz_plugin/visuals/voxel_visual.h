#ifndef WAVEMAP_RVIZ_PLUGIN_VISUALS_VOXEL_VISUAL_H_
#define WAVEMAP_RVIZ_PLUGIN_VISUALS_VOXEL_VISUAL_H_

#include <unordered_map>

#include <OgreCamera.h>
#include <OgreSceneNode.h>
#include <rviz_common/properties/bool_property.hpp>
#include <rviz_common/properties/color_property.hpp>
#include <rviz_common/properties/enum_property.hpp>
#include <rviz_common/properties/float_property.hpp>
#include <rviz_common/properties/int_property.hpp>
#include <rviz_common/properties/property.hpp>
#include <wavemap/core/config/type_selector.h>
#include <wavemap/core/indexing/index_hashes.h>
#include <wavemap/core/map/hashed_wavelet_octree.h>
#include <wavemap/core/map/map_base.h>
#include <wavemap/core/utils/time/time.h>

#include "wavemap_rviz_plugin/utils/cell_drawing.h"
#include "wavemap_rviz_plugin/visuals/cell_selector.h"

namespace wavemap::rviz_plugin {
struct VoxelColorMode : public TypeSelector<VoxelColorMode> {
  using TypeSelector<VoxelColorMode>::TypeSelector;

  enum Id : TypeId { kHeight, kProbability, kFlat };

  static constexpr std::array names = {"Height", "Probability", "Flat"};
};

/**
 * Shows the map's cells as boxes whose sizes match the cells' resolution.
 * Maps of type HashedWaveletOctree are drawn block by block. Blocks that are
 * far from the camera are drawn at a lower resolution, and large changes are
 * spread over multiple frames to keep Rviz responsive. Other maps are drawn
 * all at once and at their full resolution.
 */
class VoxelVisual : public QObject {
  Q_OBJECT
 public:  // NOLINT
  /**
   * @param map_node Scene node corresponding to the map's frame.
   * @param parent_property The property to add the settings to.
   */
  VoxelVisual(Ogre::SceneNode& map_node,
              rviz_common::properties::Property* parent_property);

  //! Draw a map, or redraw the blocks that changed if it's already shown.
  //! Pass nullptr to clear.
  void setMap(const MapBase::ConstPtr& map);

  //! Draw some of the changed blocks. Must be called for each frame.
  void update(const Ogre::Camera& camera);

 private Q_SLOTS:  // NOLINT
  void redraw();
  void terminationHeightUpdateCallback() { force_lod_update_ = true; }
  void opacityUpdateCallback();
  void colorUpdateCallback();

 private:
  struct DrawnBlock {
    CellGroup cells;
    //! Height at which the octree was cut off when drawing the block.
    IndexElement termination_height;
  };

  Ogre::SceneNode& map_node_;
  MapBase::ConstPtr map_;

  // Color settings, cached since they are read for each cell
  VoxelColorMode color_mode_ = VoxelColorMode::kHeight;
  Ogre::ColourValue flat_color_ = Ogre::ColourValue::Blue;

  // User-editable properties
  rviz_common::properties::BoolProperty visibility_property_;
  CellSelector cell_selector_;
  rviz_common::properties::IntProperty termination_height_property_;
  rviz_common::properties::FloatProperty opacity_property_;
  rviz_common::properties::EnumProperty color_mode_property_;
  rviz_common::properties::ColorProperty flat_color_property_;
  rviz_common::properties::Property frame_rate_properties_;
  rviz_common::properties::IntProperty num_queued_blocks_property_;
  rviz_common::properties::IntProperty max_ms_per_frame_property_;

  // Scene objects
  CellMaterial material_;
  std::unordered_map<Index3D, DrawnBlock, Index3DHash> drawn_blocks_;

  // Blocks that must be redrawn, with the termination height to use
  std::unordered_map<Index3D, IndexElement, Index3DHash> update_queue_;
  Timestamp last_update_time_{};
  void queueChangedBlocks(const HashedWaveletOctree& map);
  void processUpdateQueue(const HashedWaveletOctree& map,
                          const Point3D& camera_position);

  // Level of detail control
  bool force_lod_update_ = true;
  Point3D last_lod_camera_position_ = Point3D::Zero();
  void updateLevelsOfDetail(const HashedWaveletOctree& map,
                            const Point3D& camera_position,
                            bool is_perspective_camera);

  // Drawing
  CellGroup& getBlockCells(const Index3D& block_index,
                           IndexElement termination_height);
  void addCell(const OctreeIndex& cell_index, FloatingPoint cell_log_odds,
               CellGroup& cells);
  Ogre::ColourValue getCellColor(const Point3D& cell_center,
                                 FloatingPoint cell_log_odds) const;
};
}  // namespace wavemap::rviz_plugin

#endif  // WAVEMAP_RVIZ_PLUGIN_VISUALS_VOXEL_VISUAL_H_
