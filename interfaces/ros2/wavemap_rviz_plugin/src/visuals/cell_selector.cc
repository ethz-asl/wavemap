#include "wavemap_rviz_plugin/visuals/cell_selector.h"

#include <algorithm>
#include <utility>

#include <wavemap/core/utils/neighbors/grid_neighborhood.h>

namespace wavemap::rviz_plugin {
CellSelector::CellSelector(rviz_common::properties::Property* parent_property,
                           std::function<void()> redraw_map)
    : redraw_map_(std::move(redraw_map)),
      mode_property_("Cell selector", mode_.toStr().c_str(),
                     "Mode determining what cells to draw.", parent_property,
                     SLOT(modeUpdateCallback()), this),
      surface_threshold_property_(
          "Log odds threshold", surface_threshold_,
          "Classification threshold above which a cell is considered occupied. "
          "Ranges from -Inf to Inf.",
          parent_property, SLOT(thresholdUpdateCallback()), this),
      band_min_threshold_property_(
          "Min log odds", band_min_threshold_,
          "Only show cells whose occupancy exceeds this threshold. "
          "Ranges from -Inf to Inf.",
          parent_property, SLOT(thresholdUpdateCallback()), this),
      band_max_threshold_property_(
          "Max log odds", band_max_threshold_,
          "Only show cells whose occupancy falls below this threshold. "
          "Ranges from -Inf to Inf.",
          parent_property, SLOT(thresholdUpdateCallback()), this),
      unknown_threshold_property_(
          "Unknown log odds", unknown_threshold_,
          "Hide cells whose absolute occupancy falls below this threshold, "
          "considering them as unknown. Ranges from 0 to Inf.",
          parent_property, SLOT(thresholdUpdateCallback()), this) {
  for (const auto& name : CellSelectionMode::names) {
    mode_property_.addOption(name);
  }
  band_min_threshold_property_.hide();
  band_max_threshold_property_.hide();
}

void CellSelector::setMap(const MapBase::ConstPtr& map) {
  query_accelerator_.reset();
  hashed_map_ = std::dynamic_pointer_cast<const HashedWaveletOctree>(map);
  if (hashed_map_) {
    query_accelerator_.emplace(*hashed_map_);
  }
}

bool CellSelector::shouldBeDrawn(const OctreeIndex& cell_index,
                                 FloatingPoint cell_log_odds) {
  if (isUnknown(cell_log_odds)) {
    return false;
  }
  if (mode_ == CellSelectionMode::kBand) {
    return band_min_threshold_ <= cell_log_odds &&
           cell_log_odds <= band_max_threshold_;
  }
  return surface_threshold_ <= cell_log_odds &&
         (!query_accelerator_ || hasFreeNeighbor(cell_index));
}

bool CellSelector::hasFreeNeighbor(const OctreeIndex& cell_index) {
  static const auto kNeighborOffsets =
      GridNeighborhood<3>::generateIndexOffsets<Adjacency::kAnyDisjoint>();
  return std::any_of(
      kNeighborOffsets.cbegin(), kNeighborOffsets.cend(),
      [this, &cell_index](const Index3D& offset) {
        const FloatingPoint neighbor_log_odds =
            query_accelerator_->getCellValue(
                OctreeIndex{cell_index.height, cell_index.position + offset});
        return neighbor_log_odds < surface_threshold_ &&
               !isUnknown(neighbor_log_odds);
      });
}

void CellSelector::modeUpdateCallback() {
  mode_ = CellSelectionMode(mode_property_.getStdString());
  const bool surface_mode = mode_ == CellSelectionMode::kSurface;
  surface_threshold_property_.setHidden(!surface_mode);
  band_min_threshold_property_.setHidden(surface_mode);
  band_max_threshold_property_.setHidden(surface_mode);
  redraw_map_();
}

void CellSelector::thresholdUpdateCallback() {
  surface_threshold_ = surface_threshold_property_.getFloat();
  band_min_threshold_ = band_min_threshold_property_.getFloat();
  band_max_threshold_ = band_max_threshold_property_.getFloat();
  unknown_threshold_ = unknown_threshold_property_.getFloat();
  redraw_map_();
}
}  // namespace wavemap::rviz_plugin
