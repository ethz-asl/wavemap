#include "wavemap_ros/ros_server.h"

#include <algorithm>
#include <array>
#include <exception>
#include <memory>
#include <optional>
#include <string>
#include <type_traits>
#include <typeinfo>
#include <utility>

#include <wavemap/core/map/map_factory.h>
#include <wavemap/core/utils/logging.h>
#include <wavemap/io/file_conversions.h>

#include "wavemap_ros/inputs/ros_input_factory.h"
#include "wavemap_ros/map_operations/map_ros_operation_factory.h"
#include "wavemap_ros/utils/ros_log_sink.h"

namespace wavemap {
DECLARE_CONFIG_MEMBERS(RosServerConfig,
                       world_frame,
                       num_threads,
                       logging_level,
                       allow_reset_map_service);

bool RosServerConfig::isValid(bool verbose) const {
  bool all_valid = true;

  all_valid &= IS_PARAM_NE(world_frame, "", verbose);
  all_valid &= IS_PARAM_GT(num_threads, 0, verbose);
  all_valid &= IS_PARAM_TRUE(logging_level.isValid(), verbose);

  return all_valid;
}

namespace {
// Get one of the top-level sections of the config. Returns an empty section if
// it's missing, and an empty optional if it has the wrong type.
template <typename SectionT>
std::optional<SectionT> getSection(const param::Map& params,
                                   const std::string& name) {
  const auto it = params.find(name);
  if (it == params.end()) {
    return SectionT{};
  }
  const auto section = it->second.as<SectionT>();
  if (!section) {
    WAVEMAP_LOG(Error) << "Config section \"" << name << "\" must be a "
                       << (std::is_same_v<SectionT, param::Map> ? "map"
                                                                : "list")
                       << ".";
  }
  return section;
}

bool hasOnlyKnownSections(const param::Map& params) {
  constexpr std::array kSections = {"general", "map", "map_operations",
                                    "measurement_integrators", "inputs"};
  return std::all_of(params.begin(), params.end(), [&](const auto& param) {
    if (std::find(kSections.begin(), kSections.end(), param.first) !=
        kSections.end()) {
      return true;
    }
    WAVEMAP_LOG(Error) << "Unknown config section \"" << param.first << "\".";
    return false;
  });
}
}  // namespace

std::unique_ptr<RosServer> RosServer::create(rclcpp::Node::SharedPtr node,
                                             const param::Map& params,
                                             bool listen_to_tf) {
  const auto general_params = getSection<param::Map>(params, "general");
  const auto map_params = getSection<param::Map>(params, "map");
  if (!hasOnlyKnownSections(params) || !general_params || !map_params) {
    return nullptr;
  }
  const auto config = RosServerConfig::from(param::Value{*general_params});
  auto occupancy_map = MapFactory::create(param::Value{*map_params});
  if (!config || !occupancy_map) {
    return nullptr;
  }

  // NOTE: ROS throws exceptions, for example when a topic name is invalid or an
  //       image transport is not installed.
  try {
    std::unique_ptr<RosServer> server(
        new RosServer(std::move(node), *config, params,
                      std::move(occupancy_map), listen_to_tf));
    if (!server->addOperations() || !server->addIntegrators() ||
        !server->addInputs()) {
      return nullptr;
    }
    server->advertiseServices();
    return server;
  } catch (const std::exception& e) {
    WAVEMAP_LOG(Error) << "Could not set up the server: " << e.what();
    return nullptr;
  }
}

RosServer::RosServer(rclcpp::Node::SharedPtr node,
                     const RosServerConfig& config, const param::Map& params,
                     MapBase::Ptr occupancy_map, bool listen_to_tf)
    : node_(std::move(node)),
      config_(config.checkValid()),
      params_(params),
      occupancy_map_(std::move(occupancy_map)),
      thread_pool_(std::make_shared<ThreadPool>(config_.num_threads)),
      transformer_(std::make_shared<TfTransformer>(node_, listen_to_tf)),
      pipeline_(std::make_shared<Pipeline>(occupancy_map_, thread_pool_)) {
  config_.logging_level.applyTo(node_->get_logger());
  config_.logging_level.applyTo(rclcpp::get_logger(kLibraryLoggerName));
}

bool RosServer::addOperations() {
  const auto operations = getSection<param::Array>(params_, "map_operations");
  return operations &&
         std::all_of(operations->begin(), operations->end(),
                     [this](const param::Value& params) {
                       auto operation = MapRosOperationFactory::create(
                           params, node_, occupancy_map_, thread_pool_,
                           transformer_, config_.world_frame);
                       return operation &&
                              pipeline_->addOperation(std::move(operation));
                     });
}

bool RosServer::addIntegrators() {
  const auto integrators =
      getSection<param::Map>(params_, "measurement_integrators");
  return integrators && std::all_of(integrators->begin(), integrators->end(),
                                    [this](const auto& integrator) {
                                      return pipeline_->addIntegrator(
                                          integrator.first, integrator.second);
                                    });
}

bool RosServer::addInputs() {
  const auto inputs = getSection<param::Array>(params_, "inputs");
  return inputs && std::all_of(inputs->begin(), inputs->end(),
                               [this](const param::Value& params) {
                                 auto input = RosInputFactory::create(
                                     params, node_, pipeline_, transformer_,
                                     config_.world_frame);
                                 return input &&
                                        inputs_.emplace_back(std::move(input));
                               });
}

bool RosServer::saveMap(const std::filesystem::path& file_path) const {
  occupancy_map_->threshold();
  return io::mapToFile(*occupancy_map_, file_path);
}

bool RosServer::loadMap(const std::filesystem::path& file_path) {
  // Load the file into a new map, to keep the current map if loading fails
  // NOTE: We start from an empty map of the configured type, because files only
  //       load into chunked octrees if the given map already is one.
  MapBase::Ptr loaded_map = MapFactory::create(params_.at("map"));
  if (!io::fileToMap(file_path, loaded_map)) {
    RCLCPP_ERROR_STREAM(node_->get_logger(),
                        "Could not load map from file " << file_path << ".");
    return false;
  }
  const MapBase& current_map_ref = *occupancy_map_;
  const MapBase& loaded_map_ref = *loaded_map;
  if (typeid(loaded_map_ref) != typeid(current_map_ref)) {
    RCLCPP_ERROR_STREAM(node_->get_logger(),
                        "Could not load map from file "
                            << file_path
                            << ". Its type does not match the map type that "
                               "the server is configured to use.");
    return false;
  }

  // Switch to the new map
  occupancy_map_ = std::move(loaded_map);
  pipeline_->setMap(occupancy_map_);
  addIntegrators();

  // Publish it right away, instead of waiting for the next measurement
  pipeline_->runOperations(/*force_run_all=*/true);
  return true;
}

void RosServer::advertiseServices() {
  using std_srvs::srv::Trigger;
  reset_map_srv_ = node_->create_service<Trigger>(
      "~/reset_map", [this](const Trigger::Request::SharedPtr /*request*/,
                            Trigger::Response::SharedPtr response) {
        if (!config_.allow_reset_map_service) {
          response->message =
              "Resetting the map is not allowed. To change this, set "
              "general/allow_reset_map_service to true in the config file.";
          return;
        }
        occupancy_map_->clear();
        pipeline_->runOperations(/*force_run_all=*/true);
        response->success = true;
      });

  using wavemap_msgs::srv::FilePath;
  save_map_srv_ = node_->create_service<FilePath>(
      "~/save_map", [this](const FilePath::Request::SharedPtr request,
                           FilePath::Response::SharedPtr response) {
        response->success = saveMap(request->file_path);
      });
  load_map_srv_ = node_->create_service<FilePath>(
      "~/load_map", [this](const FilePath::Request::SharedPtr request,
                           FilePath::Response::SharedPtr response) {
        response->success = loadMap(request->file_path);
      });
}
}  // namespace wavemap
