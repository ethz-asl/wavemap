#ifndef WAVEMAP_ROS_MAP_OPERATIONS_MAP_ROS_OPERATION_FACTORY_H_
#define WAVEMAP_ROS_MAP_OPERATIONS_MAP_ROS_OPERATION_FACTORY_H_

#include <array>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <wavemap/core/config/param.h>
#include <wavemap/core/config/type_selector.h>
#include <wavemap/core/map/map_base.h>
#include <wavemap/core/utils/thread_pool.h>
#include <wavemap/pipeline/map_operations/map_operation_base.h>

#include "wavemap_ros/utils/tf_transformer.h"

namespace wavemap {
struct MapRosOperationType : public TypeSelector<MapRosOperationType> {
  using TypeSelector<MapRosOperationType>::TypeSelector;

  enum Id : TypeId { kPublishMap, kPublishPointcloud, kCropMap };

  static constexpr std::array names = {"publish_map", "publish_pointcloud",
                                       "crop_map"};
};

class MapRosOperationFactory {
 public:
  //! Create one of the operations above, or an operation from wavemap's C++
  //! library. Returns nullptr if the params are invalid.
  static std::unique_ptr<MapOperationBase> create(
      const param::Value& params, rclcpp::Node::SharedPtr node,
      MapBase::Ptr occupancy_map, std::shared_ptr<ThreadPool> thread_pool,
      std::shared_ptr<const TfTransformer> transformer,
      std::string world_frame);
};
}  // namespace wavemap

#endif  // WAVEMAP_ROS_MAP_OPERATIONS_MAP_ROS_OPERATION_FACTORY_H_
