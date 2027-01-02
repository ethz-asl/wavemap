#ifndef WAVEMAP_RVIZ_PLUGIN_VISUALS_SLICE_VISUAL_H_
#define WAVEMAP_RVIZ_PLUGIN_VISUALS_SLICE_VISUAL_H_

#include <OgreSceneNode.h>
#include <rviz_common/properties/bool_property.hpp>
#include <rviz_common/properties/enum_property.hpp>
#include <rviz_common/properties/float_property.hpp>
#include <rviz_common/properties/property.hpp>
#include <wavemap/core/config/type_selector.h>
#include <wavemap/core/map/map_base.h>

#include "wavemap_rviz_plugin/utils/cell_drawing.h"

namespace wavemap::rviz_plugin {
struct SliceColorMode : public TypeSelector<SliceColorMode> {
  using TypeSelector<SliceColorMode>::TypeSelector;

  enum Id : TypeId { kProbability, kRaw };

  static constexpr std::array names = {"Probability", "Raw"};
};

/**
 * Shows a horizontal slice of the map, as squares whose sizes match the
 * resolution of the cells they intersect.
 */
class SliceVisual : public QObject {
  Q_OBJECT
 public:  // NOLINT
  /**
   * @param map_node Scene node corresponding to the map's frame.
   * @param parent_property The property to add the settings to.
   */
  SliceVisual(Ogre::SceneNode& map_node,
              rviz_common::properties::Property* parent_property);

  //! Draw a map, or redraw it after it changed. Pass nullptr to clear.
  void setMap(MapBase::ConstPtr map);

 private Q_SLOTS:  // NOLINT
  void redraw();
  void opacityUpdateCallback();

 private:
  MapBase::ConstPtr map_;

  // User-editable properties
  rviz_common::properties::BoolProperty visibility_property_;
  rviz_common::properties::FloatProperty min_log_odds_property_;
  rviz_common::properties::FloatProperty max_log_odds_property_;
  rviz_common::properties::FloatProperty slice_height_property_;
  rviz_common::properties::FloatProperty opacity_property_;
  rviz_common::properties::EnumProperty color_mode_property_;

  // Scene objects
  CellMaterial material_;
  CellGroup cells_;
};
}  // namespace wavemap::rviz_plugin

#endif  // WAVEMAP_RVIZ_PLUGIN_VISUALS_SLICE_VISUAL_H_
