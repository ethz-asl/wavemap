#include "wavemap_rviz_plugin/wavemap_map_display.h"

#include <memory>
#include <string>
#include <utility>

#include <OgreCamera.h>
#include <OgreSceneNode.h>
#include <QFileDialog>
#include <QFileInfo>
#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/frame_manager_iface.hpp>
#include <rviz_common/properties/int_property.hpp>
#include <rviz_common/properties/status_property.hpp>
#include <rviz_common/view_controller.hpp>
#include <rviz_common/view_manager.hpp>
#include <wavemap/core/utils/profile/profiler_interface.h>
#include <wavemap/io/file_conversions.h>
#include <wavemap_ros_conversions/map_msg_conversions.h>

namespace wavemap::rviz_plugin {
using rviz_common::properties::StatusProperty;

WavemapMapDisplay::WavemapMapDisplay()
    : source_property_("Source", SourceMode::names[SourceMode::kTopic],
                       "Where to load the map from.", this,
                       SLOT(sourceUpdateCallback())),
      request_full_map_property_(
          "Full map update", "Request",
          "Ask the wavemap server to publish its whole map again, instead of "
          "only the parts that change.",
          this, SLOT(requestFullMapCallback()), this),
      choose_file_property_("Loaded map", "Choose file",
                            "Choose a map file to show.", this,
                            SLOT(chooseFileCallback()), this),
      voxel_visual_properties_("Render voxels", QVariant(),
                               "Properties for the voxel-based visualization.",
                               this),
      slice_visual_properties_("Render slice", QVariant(),
                               "Properties for the slice visualization.", this),
      request_server_reset_property_(
          "Reset server", "Request", "Ask the wavemap server to reset its map.",
          this, SLOT(requestServerResetCallback()), this, Qt::red) {
  for (const auto& name : SourceMode::names) {
    source_property_.addOption(name);
  }
  choose_file_property_.hide();

  // The server publishes large maps as a burst of messages that only contain
  // some of the blocks, so make sure that Rviz doesn't drop any of them
  constexpr int kQueueDepth = 100;
  qos_profile.keep_last(kQueueDepth);
  topic_property_->subProp("Depth")->setValue(kQueueDepth);
}

void WavemapMapDisplay::onInitialize() {
  voxel_visual_ =
      std::make_unique<VoxelVisual>(*scene_node_, &voxel_visual_properties_);
  slice_visual_ =
      std::make_unique<SliceVisual>(*scene_node_, &slice_visual_properties_);
  RTDClass::onInitialize();
}

void WavemapMapDisplay::update(UpdateInterval /*wall_dt*/,
                               UpdateInterval /*ros_dt*/) {
  ProfilerZoneScoped;
  // Request the full map once we can receive it
  if (needs_full_map_ && subscription_ &&
      0 < subscription_->get_publisher_count() &&
      full_map_client_->service_is_ready()) {
    requestFullMapCallback();
    needs_full_map_ = false;
  }

  if (!map_) {
    return;
  }

  // Update the map's pose
  if (isTopicMode()) {
    Ogre::Vector3 position;
    Ogre::Quaternion orientation;
    if (!context_->getFrameManager()->getTransform(map_frame_, position,
                                                   orientation)) {
      setMissingTransformToFixedFrame(map_frame_);
      return;
    }
    setTransformOk();
    scene_node_->setPosition(position);
    scene_node_->setOrientation(orientation);
  }

  // Update the voxels based on the current point of view
  if (const auto* view = context_->getViewManager()->getCurrent(); view) {
    voxel_visual_->update(*view->getCamera());
  }
}

void WavemapMapDisplay::reset() {
  RTDClass::reset();
  // Maps from files are kept, since there's no topic to receive them from again
  if (isTopicMode()) {
    setMap(nullptr);
    needs_full_map_ = true;
  }
}

void WavemapMapDisplay::subscribe() {
  if (!isTopicMode()) {
    return;
  }
  RTDClass::subscribe();
  if (!subscription_) {
    return;
  }

  // Connect to the services that belong to the map topic
  const std::string topic_name = subscription_->get_topic_name();
  const std::string server_namespace =
      topic_name.substr(0, topic_name.rfind('/'));
  const auto node = rviz_ros_node_.lock()->get_raw_node();
  full_map_client_ =
      node->create_client<std_srvs::srv::Empty>(topic_name + "_request_full");
  server_reset_client_ = node->create_client<std_srvs::srv::Trigger>(
      server_namespace + "/reset_map");
}

void WavemapMapDisplay::unsubscribe() {
  RTDClass::unsubscribe();
  full_map_client_.reset();
  server_reset_client_.reset();
}

void WavemapMapDisplay::processMessage(
    wavemap_msgs::msg::Map::ConstSharedPtr msg) {
  ProfilerZoneScoped;
  MapBase::Ptr map = map_;
  if (!convert::rosMsgToMap(*msg, map)) {
    setStatus(StatusProperty::Error, "Map", "Received an invalid map message");
    return;
  }
  setStatus(StatusProperty::Ok, "Map", "OK");
  map_frame_ = msg->header.frame_id;
  setMap(std::move(map));
}

void WavemapMapDisplay::setMap(MapBase::Ptr map) {
  map_ = std::move(map);
  voxel_visual_->setMap(map_);
  slice_visual_->setMap(map_);
}

bool WavemapMapDisplay::isTopicMode() {
  return SourceMode(source_property_.getStdString()) == SourceMode::kTopic;
}

void WavemapMapDisplay::sourceUpdateCallback() {
  const bool topic_mode = isTopicMode();
  topic_property_->setHidden(!topic_mode);
  request_full_map_property_.setHidden(!topic_mode);
  request_server_reset_property_.setHidden(!topic_mode);
  choose_file_property_.setHidden(topic_mode);
  choose_file_property_.resetText();

  // Clear the map, and show it in the fixed frame until its pose is known
  setMap(nullptr);
  scene_node_->resetToInitialState();
  updateTopic();
}

bool WavemapMapDisplay::isServiceReady(
    const rclcpp::ClientBase::SharedPtr& client) {
  if (!client) {
    setStatus(StatusProperty::Error, "Server",
              "Not connected, because the display is disabled or has no valid "
              "topic");
    return false;
  }
  if (!client->service_is_ready()) {
    setStatus(StatusProperty::Error, "Server",
              QString("Service '%1' is not available. Is the wavemap server "
                      "running, and is the topic correct?")
                  .arg(client->get_service_name()));
    return false;
  }
  setStatus(StatusProperty::Ok, "Server", "OK");
  return true;
}

void WavemapMapDisplay::requestFullMapCallback() {
  if (isServiceReady(full_map_client_)) {
    full_map_client_->async_send_request(
        std::make_shared<std_srvs::srv::Empty::Request>());
  }
}

void WavemapMapDisplay::requestServerResetCallback() {
  using ServiceT = std_srvs::srv::Trigger;
  if (isServiceReady(server_reset_client_)) {
    server_reset_client_->async_send_request(
        std::make_shared<ServiceT::Request>(),
        [this](rclcpp::Client<ServiceT>::SharedFuture future) {
          const auto response = future.get();
          if (!response->success) {
            setStatus(StatusProperty::Error, "Server",
                      "Failed to reset the map: " +
                          QString::fromStdString(response->message));
          }
        });
  }
}

void WavemapMapDisplay::chooseFileCallback() {
  const QString file_path = QFileDialog::getOpenFileName(
      nullptr, "Choose a map", QString(), "Wavemap maps (*.wvmp);;All (*)");
  if (file_path.isEmpty()) {
    return;
  }
  MapBase::Ptr map;
  if (!io::fileToMap(file_path.toStdString(), map)) {
    setStatus(StatusProperty::Error, "Map", "Could not load " + file_path);
    return;
  }
  setStatus(StatusProperty::Ok, "Map", "OK");
  choose_file_property_.setText(QFileInfo(file_path).fileName());
  setMap(std::move(map));
}
}  // namespace wavemap::rviz_plugin

PLUGINLIB_EXPORT_CLASS(wavemap::rviz_plugin::WavemapMapDisplay,
                       rviz_common::Display)
