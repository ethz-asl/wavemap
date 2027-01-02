#ifndef WAVEMAP_ROS_CONVERSIONS_CONFIG_CONVERSIONS_H_
#define WAVEMAP_ROS_CONVERSIONS_CONFIG_CONVERSIONS_H_

#include <filesystem>
#include <optional>
#include <string>

#include <wavemap/core/config/param.h>

namespace wavemap::convert {
/**
 * Load wavemap's parameters from a YAML file.
 * @return An empty optional if the file can't be read, isn't valid YAML or
 *         contains empty values or duplicate keys.
 * @note Quoted values are always loaded as strings.
 */
std::optional<param::Map> yamlFileToParams(
    const std::filesystem::path& file_path);

/**
 * Load wavemap's parameters from a string that contains YAML. Behaves the same
 * as yamlFileToParams.
 */
std::optional<param::Map> yamlStringToParams(const std::string& yaml);
}  // namespace wavemap::convert

#endif  // WAVEMAP_ROS_CONVERSIONS_CONFIG_CONVERSIONS_H_
