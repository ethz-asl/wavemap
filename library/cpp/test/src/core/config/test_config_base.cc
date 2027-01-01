#include <string>

#include <gtest/gtest.h>

#include "wavemap/core/config/config_base.h"

namespace wavemap {
struct TestConfig : ConfigBase<TestConfig, 4> {
  bool flag = false;
  int count = 1;
  Meters<FloatingPoint> distance = 2.f;
  std::string name = "default";

  static MemberMap memberMap;

  bool isValid(bool verbose) const override {
    return IS_PARAM_GT(count, 0, verbose);
  }
};

DECLARE_CONFIG_MEMBERS(TestConfig,
                       flag,
                       count,
                       distance,
                       name);

TEST(ConfigBaseTest, MemberMap) {
  ASSERT_EQ(TestConfig::memberMap.size(), 4u);
  EXPECT_EQ(TestConfig::memberMap[0].name, "flag");
  EXPECT_EQ(TestConfig::memberMap[1].name, "count");
  EXPECT_EQ(TestConfig::memberMap[2].name, "distance");
  EXPECT_EQ(TestConfig::memberMap[3].name, "name");
}

TEST(ConfigBaseTest, LoadFromParams) {
  const param::Value params{param::Map{
      {"flag", param::Value{true}},
      {"count", param::Value{3}},
      {"distance", param::Value{param::Map{{"meters", param::Value{4.f}}}}},
      {"name", param::Value{std::string{"loaded"}}}}};
  const auto config = TestConfig::from(params);
  ASSERT_TRUE(config.has_value());
  EXPECT_EQ(config->flag, true);
  EXPECT_EQ(config->count, 3);
  EXPECT_EQ(config->distance, 4.f);
  EXPECT_EQ(config->name, "loaded");
}

TEST(ConfigBaseTest, RejectInvalidParams) {
  EXPECT_TRUE(TestConfig::from(param::Value{param::Map{}}));
  EXPECT_FALSE(
      TestConfig::from(param::Value{param::Map{{"count", param::Value{0}}}}));
}

TEST(ConfigBaseTest, EqualityOperators) {
  TestConfig config_a;
  TestConfig config_b;
  EXPECT_TRUE(config_a == config_b);
  EXPECT_FALSE(config_a != config_b);

  config_b.name = "other";
  EXPECT_FALSE(config_a == config_b);
  EXPECT_TRUE(config_a != config_b);
}
}  // namespace wavemap
