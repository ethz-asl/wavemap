#include <filesystem>
#include <string>

#include <gtest/gtest.h>
#include <wavemap/core/common.h>

#include "wavemap_ros_conversions/config_conversions.h"

namespace wavemap {
TEST(ConfigConversionsTest, ScalarTypes) {
  const auto params = convert::yamlStringToParams(R"(
bool: true
int: -3
float: 0.5
exponent: 1e-3
string: map
quoted_bool: "true"
quoted_int: '3'
quoted_empty: ""
)");
  ASSERT_TRUE(params);
  EXPECT_EQ(params->at("bool").as<bool>(), true);
  EXPECT_EQ(params->at("int").as<int>(), -3);
  EXPECT_EQ(params->at("float").as<FloatingPoint>(), 0.5f);
  EXPECT_EQ(params->at("exponent").as<FloatingPoint>(), 1e-3f);
  EXPECT_EQ(params->at("string").as<std::string>(), "map");
  EXPECT_EQ(params->at("quoted_bool").as<std::string>(), "true");
  EXPECT_EQ(params->at("quoted_int").as<std::string>(), "3");
  EXPECT_EQ(params->at("quoted_empty").as<std::string>(), "");
}

TEST(ConfigConversionsTest, NestedMapsAndArrays) {
  const auto params = convert::yamlStringToParams(R"(
map:
  min_cell_width: { meters: 0.1 }
inputs:
  - topic_name: first
  - topic_name: second
empty_array: []
)");
  ASSERT_TRUE(params);
  const auto min_cell_width = params->at("map").getChild("min_cell_width");
  ASSERT_TRUE(min_cell_width);
  EXPECT_EQ(min_cell_width->getChildAs<FloatingPoint>("meters"), 0.1f);

  const auto inputs = params->at("inputs").as<param::Array>();
  ASSERT_TRUE(inputs);
  ASSERT_EQ(inputs->size(), 2u);
  EXPECT_EQ(inputs->at(0).getChildAs<std::string>("topic_name"), "first");
  EXPECT_EQ(inputs->at(1).getChildAs<std::string>("topic_name"), "second");

  const auto empty_array = params->at("empty_array").as<param::Array>();
  ASSERT_TRUE(empty_array);
  EXPECT_TRUE(empty_array->empty());
}

TEST(ConfigConversionsTest, RejectInvalidYaml) {
  for (const std::string yaml : {"", "just a string", "[1, 2]", "map: {",
                                 "map:", "map: [~]", "map: 1\nmap: 2"}) {
    EXPECT_FALSE(convert::yamlStringToParams(yaml)) << "For YAML: " << yaml;
  }
}

TEST(ConfigConversionsTest, RejectUnreadableFiles) {
  EXPECT_FALSE(convert::yamlFileToParams(""));
  EXPECT_FALSE(convert::yamlFileToParams("/does/not/exist.yaml"));
  EXPECT_FALSE(
      convert::yamlFileToParams(std::filesystem::temp_directory_path()));
}
}  // namespace wavemap
