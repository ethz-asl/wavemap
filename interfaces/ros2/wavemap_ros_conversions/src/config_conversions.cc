#include "wavemap_ros_conversions/config_conversions.h"

#include <exception>
#include <string>

#include <wavemap/core/utils/logging.h>
#include <yaml-cpp/yaml.h>

namespace wavemap::convert {
namespace {
// NOTE: These helpers report errors by throwing YAML::Exception, just like
//       yaml-cpp itself. All exceptions are caught in this file, including the
//       ones that the standard library throws when reading the file fails.
param::Value toParamValue(const YAML::Node& node);

param::Value toParamScalar(const YAML::Node& node) {
  // NOTE: yaml-cpp tags unquoted scalars with "?" and quoted ones with "!".
  if (node.Tag() == "?") {
    if (bool value; YAML::convert<bool>::decode(node, value)) {
      return param::Value{value};
    }
    if (int value; YAML::convert<int>::decode(node, value)) {
      return param::Value{value};
    }
    if (double value; YAML::convert<double>::decode(node, value)) {
      return param::Value{value};
    }
  }
  return param::Value{node.Scalar()};
}

param::Array toParamArray(const YAML::Node& node) {
  param::Array array;
  array.reserve(node.size());
  for (const auto& element : node) {
    array.emplace_back(toParamValue(element));
  }
  return array;
}

param::Map toParamMap(const YAML::Node& node) {
  param::Map map;
  for (const auto& entry : node) {
    const auto key = entry.first.as<std::string>();
    if (!map.emplace(key, toParamValue(entry.second)).second) {
      throw YAML::Exception(entry.first.Mark(), "duplicate key \"" + key + '"');
    }
  }
  return map;
}

param::Value toParamValue(const YAML::Node& node) {
  switch (node.Type()) {
    case YAML::NodeType::Scalar:
      return toParamScalar(node);
    case YAML::NodeType::Sequence:
      return param::Value{toParamArray(node)};
    case YAML::NodeType::Map:
      return param::Value{toParamMap(node)};
    default:
      throw YAML::Exception(node.Mark(), "empty value");
  }
}

param::Map rootToParamMap(const YAML::Node& root) {
  if (!root.IsMap()) {
    throw YAML::Exception(root.Mark(), "expected a map at the top level");
  }
  return toParamMap(root);
}
}  // namespace

std::optional<param::Map> yamlFileToParams(
    const std::filesystem::path& file_path) {
  try {
    return rootToParamMap(YAML::LoadFile(file_path.string()));
  } catch (const std::exception& e) {
    WAVEMAP_LOG(Error) << "Could not load config file " << file_path << ": "
                       << e.what();
    return std::nullopt;
  }
}

std::optional<param::Map> yamlStringToParams(const std::string& yaml) {
  try {
    return rootToParamMap(YAML::Load(yaml));
  } catch (const std::exception& e) {
    WAVEMAP_LOG(Error) << "Could not load config: " << e.what();
    return std::nullopt;
  }
}
}  // namespace wavemap::convert
