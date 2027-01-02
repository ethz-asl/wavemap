#ifndef WAVEMAP_RVIZ_PLUGIN_WAVEMAP_MAP_DISPLAY_H_
#define WAVEMAP_RVIZ_PLUGIN_WAVEMAP_MAP_DISPLAY_H_

#include <chrono>
#include <memory>
#include <string>

#include <rclcpp/client.hpp>
#include <rclcpp/version.h>
#include <rviz_common/properties/enum_property.hpp>
#include <rviz_common/properties/property.hpp>
#include <rviz_common/ros_topic_display.hpp>
#include <std_srvs/srv/empty.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <wavemap/core/config/type_selector.h>
#include <wavemap/core/map/map_base.h>
#include <wavemap_msgs/msg/map.hpp>

#include "wavemap_rviz_plugin/utils/button_property.h"
#include "wavemap_rviz_plugin/visuals/slice_visual.h"
#include "wavemap_rviz_plugin/visuals/voxel_visual.h"

namespace wavemap::rviz_plugin {
struct SourceMode : public TypeSelector<SourceMode> {
  using TypeSelector<SourceMode>::TypeSelector;

  enum Id : TypeId { kTopic, kFile };

  static constexpr std::array names = {"Topic", "File"};
};

/**
 * Rviz display that shows maps from a wavemap server or from a file.
 * @note Rviz receives messages, handles user input and calls update() in the
 *       same thread, so the map doesn't need to be protected by a mutex.
 */
class WavemapMapDisplay
    : public rviz_common::RosTopicDisplay<wavemap_msgs::msg::Map> {
  Q_OBJECT
 public:  // NOLINT
#if RCLCPP_VERSION_GTE(32, 0, 0)
  using UpdateInterval = std::chrono::nanoseconds;
#else
  using UpdateInterval = float;
#endif

  WavemapMapDisplay();

  void update(UpdateInterval wall_dt, UpdateInterval ros_dt) override;
  void reset() override;

 protected:
  void onInitialize() override;
  void subscribe() override;
  void unsubscribe() override;
  void processMessage(wavemap_msgs::msg::Map::ConstSharedPtr msg) override;

  // NOTE: The map's pose is updated in each frame, so unlike for other displays
  //       there's no need to reset when the fixed frame changes.
  void fixedFrameChanged() override {}

 private Q_SLOTS:  // NOLINT
  void sourceUpdateCallback();
  void requestFullMapCallback();
  void requestServerResetCallback();
  void chooseFileCallback();

 private:
  MapBase::Ptr map_;
  std::string map_frame_;
  void setMap(MapBase::Ptr map);

  // User-editable properties
  rviz_common::properties::EnumProperty source_property_;
  ButtonProperty request_full_map_property_;
  ButtonProperty choose_file_property_;
  rviz_common::properties::Property voxel_visual_properties_;
  rviz_common::properties::Property slice_visual_properties_;
  ButtonProperty request_server_reset_property_;
  bool isTopicMode();

  // Services of the server that publishes the map
  rclcpp::Client<std_srvs::srv::Empty>::SharedPtr full_map_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr server_reset_client_;
  //! Whether we still have to request the parts of the map that were published
  //! before we subscribed.
  bool needs_full_map_ = true;
  bool isServiceReady(const rclcpp::ClientBase::SharedPtr& client);

  std::unique_ptr<VoxelVisual> voxel_visual_;
  std::unique_ptr<SliceVisual> slice_visual_;
};
}  // namespace wavemap::rviz_plugin

#endif  // WAVEMAP_RVIZ_PLUGIN_WAVEMAP_MAP_DISPLAY_H_
