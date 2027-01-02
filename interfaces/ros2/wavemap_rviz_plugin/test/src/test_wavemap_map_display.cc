#include <memory>

#include <gtest/gtest.h>
#include <pluginlib/class_loader.hpp>
#include <rviz_common/display.hpp>

namespace wavemap::rviz_plugin {
TEST(WavemapMapDisplayTest, LoadPluginWithDefaultSettings) {
  pluginlib::ClassLoader<rviz_common::Display> loader("rviz_common",
                                                      "rviz_common::Display");
  const std::shared_ptr<rviz_common::Display> display =
      loader.createSharedInstance("wavemap_rviz_plugin/WavemapMap");
  ASSERT_NE(display, nullptr);

  EXPECT_EQ(display->subProp("Source")->getValue().toString(), "Topic");
  EXPECT_FALSE(display->subProp("Topic")->getHidden());
  EXPECT_TRUE(display->subProp("Loaded map")->getHidden());
  // The server splits large maps over multiple messages, so the subscriber must
  // be able to queue all of them
  EXPECT_EQ(display->subProp("Topic")->subProp("Depth")->getValue().toInt(),
            100);
}
}  // namespace wavemap::rviz_plugin
