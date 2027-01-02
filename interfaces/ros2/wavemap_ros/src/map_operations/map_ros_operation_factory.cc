#include "wavemap_ros/map_operations/map_ros_operation_factory.h"

#include <memory>
#include <string>
#include <utility>

#include <wavemap/core/utils/logging.h>
#include <wavemap/core/utils/print/container.h>
#include <wavemap/pipeline/map_operations/map_operation_factory.h>

#include "wavemap_ros/map_operations/crop_map_operation.h"
#include "wavemap_ros/map_operations/publish_map_operation.h"
#include "wavemap_ros/map_operations/publish_pointcloud_operation.h"

namespace wavemap {
std::unique_ptr<MapOperationBase> MapRosOperationFactory::create(
    const param::Value& params, rclcpp::Node::SharedPtr node,
    MapBase::Ptr occupancy_map, std::shared_ptr<ThreadPool> thread_pool,
    std::shared_ptr<const TfTransformer> transformer, std::string world_frame) {
  const auto type_name = param::getTypeStr(params);
  if (!type_name) {
    return nullptr;
  }

  if (const MapOperationType type{*type_name}; type.isValid()) {
    return MapOperationFactory::create(type, params, std::move(occupancy_map));
  }

  const MapRosOperationType ros_type{*type_name};
  if (!ros_type.isValid()) {
    WAVEMAP_LOG(Error) << "Unknown map operation type \"" << *type_name
                       << "\". Supported types are ["
                       << print::sequence(MapRosOperationType::names) << ", "
                       << print::sequence(MapOperationType::names) << "].";
    return nullptr;
  }
  switch (ros_type.toTypeId()) {
    case MapRosOperationType::kPublishMap:
      if (const auto config = PublishMapOperationConfig::from(params); config) {
        return std::make_unique<PublishMapOperation>(
            *config, std::move(node), std::move(occupancy_map),
            std::move(thread_pool), std::move(world_frame));
      }
      break;
    case MapRosOperationType::kPublishPointcloud:
      if (const auto config = PublishPointcloudOperationConfig::from(params);
          config) {
        return std::make_unique<PublishPointcloudOperation>(
            *config, std::move(node), std::move(occupancy_map),
            std::move(world_frame));
      }
      break;
    case MapRosOperationType::kCropMap:
      if (const auto config = CropMapOperationConfig::from(params); config) {
        return std::make_unique<CropMapOperation>(
            *config, std::move(occupancy_map), std::move(transformer),
            std::move(world_frame));
      }
      break;
  }
  return nullptr;
}
}  // namespace wavemap
