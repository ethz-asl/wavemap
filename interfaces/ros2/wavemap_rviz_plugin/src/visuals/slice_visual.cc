#include "wavemap_rviz_plugin/visuals/slice_visual.h"

#include <utility>

#include <wavemap/core/indexing/index_conversions.h>

#include "wavemap_rviz_plugin/utils/color_conversions.h"

namespace wavemap::rviz_plugin {
SliceVisual::SliceVisual(Ogre::SceneNode& map_node,
                         rviz_common::properties::Property* parent_property)
    : visibility_property_(
          "Enable", false,
          "Whether to show the octree as a multi-resolution grid.",
          parent_property, SLOT(redraw()), this),
      min_log_odds_property_("Min log odds", -1e6f, "Ranges from -Inf to Inf.",
                             parent_property, SLOT(redraw()), this),
      max_log_odds_property_("Max log odds", 1e6f, "Ranges from -Inf to Inf.",
                             parent_property, SLOT(redraw()), this),
      slice_height_property_("Slice height", 0.f,
                             "Z-coordinate of the map slice to display.",
                             parent_property, SLOT(redraw()), this),
      opacity_property_("Alpha", 1.f, "Opacity of the displayed visuals.",
                        parent_property, SLOT(opacityUpdateCallback()), this),
      color_mode_property_("Color mode",
                           SliceColorMode::names[SliceColorMode::kProbability],
                           "Mode determining the cell colors.", parent_property,
                           SLOT(redraw()), this),
      cells_(map_node, material_) {
  for (const auto& name : SliceColorMode::names) {
    color_mode_property_.addOption(name);
  }
  opacity_property_.setMin(0.f);
  opacity_property_.setMax(1.f);
}

void SliceVisual::setMap(MapBase::ConstPtr map) {
  map_ = std::move(map);
  redraw();
}

void SliceVisual::redraw() {
  cells_.beginUpdate();
  if (map_ && visibility_property_.getBool()) {
    const FloatingPoint min_cell_width = map_->getMinCellWidth();
    const FloatingPoint min_log_odds = min_log_odds_property_.getFloat();
    const FloatingPoint max_log_odds = max_log_odds_property_.getFloat();
    const FloatingPoint slice_height = slice_height_property_.getFloat();
    const SliceColorMode color_mode(color_mode_property_.getStdString());
    map_->forEachLeaf(
        [&](const OctreeIndex& cell_index, FloatingPoint cell_log_odds) {
          // Skip cells that don't intersect the slice
          const FloatingPoint cell_width =
              convert::heightToCellWidth(min_cell_width, cell_index.height);
          const FloatingPoint min_z =
              convert::nodeIndexToMinCorner(cell_index, min_cell_width).z();
          if (slice_height < min_z || min_z + cell_width <= slice_height) {
            return;
          }

          // Skip cells that don't meet the occupancy thresholds
          if (cell_log_odds < min_log_odds || max_log_odds < cell_log_odds) {
            return;
          }

          Point3D center =
              convert::nodeIndexToCenterPoint(cell_index, min_cell_width);
          center.z() = slice_height;
          cells_.addCell(
              center, {cell_width, cell_width, 0.f},
              color_mode == SliceColorMode::kRaw
                  ? scalarToColor(cell_log_odds, min_log_odds, max_log_odds)
                  : logOddsToColor(cell_log_odds));
        });
  }
  cells_.endUpdate();
}

void SliceVisual::opacityUpdateCallback() {
  material_.setOpacity(opacity_property_.getFloat());
}
}  // namespace wavemap::rviz_plugin
