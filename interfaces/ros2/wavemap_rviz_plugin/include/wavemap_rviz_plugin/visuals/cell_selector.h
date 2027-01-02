#ifndef WAVEMAP_RVIZ_PLUGIN_VISUALS_CELL_SELECTOR_H_
#define WAVEMAP_RVIZ_PLUGIN_VISUALS_CELL_SELECTOR_H_

#include <functional>
#include <memory>
#include <optional>

#include <rviz_common/properties/enum_property.hpp>
#include <rviz_common/properties/float_property.hpp>
#include <rviz_common/properties/property.hpp>
#include <wavemap/core/config/type_selector.h>
#include <wavemap/core/map/hashed_wavelet_octree.h>
#include <wavemap/core/map/map_base.h>
#include <wavemap/core/utils/query/query_accelerator.h>

namespace wavemap::rviz_plugin {
struct CellSelectionMode : public TypeSelector<CellSelectionMode> {
  using TypeSelector<CellSelectionMode>::TypeSelector;

  enum Id : TypeId { kSurface, kBand };

  static constexpr std::array names = {"Surface", "Band"};
};

/**
 * Decides which of the map's cells are drawn, based on the user's settings.
 */
class CellSelector : public QObject {
  Q_OBJECT
 public:  // NOLINT
  /**
   * @param parent_property The property to add the settings to.
   * @param redraw_map Called when the user changes a setting.
   */
  CellSelector(rviz_common::properties::Property* parent_property,
               std::function<void()> redraw_map);

  //! Set the map to select cells from. Must also be called when it changed.
  void setMap(const MapBase::ConstPtr& map);

  bool shouldBeDrawn(const OctreeIndex& cell_index,
                     FloatingPoint cell_log_odds);

 private Q_SLOTS:  // NOLINT
  void modeUpdateCallback();
  void thresholdUpdateCallback();

 private:
  const std::function<void()> redraw_map_;

  // Settings, cached since they are read for each cell
  CellSelectionMode mode_ = CellSelectionMode::kSurface;
  FloatingPoint surface_threshold_ = 1e-3f;
  FloatingPoint band_min_threshold_ = 1e-3f;
  FloatingPoint band_max_threshold_ = 1e6f;
  FloatingPoint unknown_threshold_ = 1e-4f;

  // User-editable properties
  rviz_common::properties::EnumProperty mode_property_;
  rviz_common::properties::FloatProperty surface_threshold_property_;
  rviz_common::properties::FloatProperty band_min_threshold_property_;
  rviz_common::properties::FloatProperty band_max_threshold_property_;
  rviz_common::properties::FloatProperty unknown_threshold_property_;

  // Used to look up the neighbors of cells
  // NOTE: This is only available for maps of type HashedWaveletOctree. For
  //       other maps, hidden cells inside obstacles are also drawn.
  std::shared_ptr<const HashedWaveletOctree> hashed_map_;
  std::optional<QueryAccelerator<HashedWaveletOctree>> query_accelerator_;

  bool isUnknown(FloatingPoint log_odds) const {
    return std::abs(log_odds) < unknown_threshold_;
  }
  bool hasFreeNeighbor(const OctreeIndex& cell_index);
};
}  // namespace wavemap::rviz_plugin

#endif  // WAVEMAP_RVIZ_PLUGIN_VISUALS_CELL_SELECTOR_H_
