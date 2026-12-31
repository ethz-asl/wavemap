#include <chrono>
#include <thread>

#include <gtest/gtest.h>

#include "wavemap/core/utils/profile/resource_monitor.h"
#include "wavemap/core/utils/time/time.h"

namespace wavemap {
class ResourceMonitorTest : public ::testing::Test {
 protected:
  ResourceMonitor resource_monitor;
};

TEST_F(ResourceMonitorTest, InitialState) {
  EXPECT_FALSE(resource_monitor.isRunning());
  EXPECT_EQ(resource_monitor.getLastEpisodeCpuTime(), 0.0);
  EXPECT_EQ(resource_monitor.getLastEpisodeWallTime(), 0.0);
  EXPECT_EQ(resource_monitor.getTotalCpuTime(), 0.0);
  EXPECT_EQ(resource_monitor.getTotalWallTime(), 0.0);
}

TEST_F(ResourceMonitorTest, Start) {
  resource_monitor.start();
  EXPECT_TRUE(resource_monitor.isRunning());
}

TEST_F(ResourceMonitorTest, Stop) {
  resource_monitor.start();
  resource_monitor.stop();
  EXPECT_FALSE(resource_monitor.isRunning());
}

TEST_F(ResourceMonitorTest, Reset) {
  resource_monitor.start();
  std::this_thread::sleep_for(std::chrono::milliseconds(1));
  resource_monitor.stop();

  resource_monitor.reset();
  EXPECT_FALSE(resource_monitor.isRunning());
  EXPECT_EQ(resource_monitor.getLastEpisodeCpuTime(), 0.0);
  EXPECT_EQ(resource_monitor.getLastEpisodeWallTime(), 0.0);
  EXPECT_EQ(resource_monitor.getTotalCpuTime(), 0.0);
  EXPECT_EQ(resource_monitor.getTotalWallTime(), 0.0);
}

TEST_F(ResourceMonitorTest, DurationTracking) {
  const std::chrono::milliseconds first_sleep_duration(100);
  const Timestamp first_start_time = Time::now();
  resource_monitor.start();
  std::this_thread::sleep_for(first_sleep_duration);
  resource_monitor.stop();
  const double first_duration_lower_bound_s =
      time::to_seconds<double>(first_sleep_duration);
  const double first_duration_upper_bound_s =
      time::to_seconds<double>(Time::now() - first_start_time);

  const double first_wall_time_s = resource_monitor.getLastEpisodeWallTime();
  EXPECT_GE(first_wall_time_s, first_duration_lower_bound_s);
  EXPECT_LE(first_wall_time_s, first_duration_upper_bound_s);

  const double first_cpu_time_s = resource_monitor.getLastEpisodeCpuTime();
  EXPECT_GT(first_cpu_time_s, 0.0);  // CPU time should be non-zero

  EXPECT_EQ(resource_monitor.getTotalWallTime(), first_wall_time_s);
  EXPECT_EQ(resource_monitor.getTotalCpuTime(), first_cpu_time_s);

  const std::chrono::milliseconds second_sleep_duration(50);
  const Timestamp second_start_time = Time::now();
  resource_monitor.start();
  std::this_thread::sleep_for(second_sleep_duration);
  resource_monitor.stop();
  const double second_duration_lower_bound_s =
      time::to_seconds<double>(second_sleep_duration);
  const double second_duration_upper_bound_s =
      time::to_seconds<double>(Time::now() - second_start_time);

  const double second_wall_time_s = resource_monitor.getLastEpisodeWallTime();
  EXPECT_GE(second_wall_time_s, second_duration_lower_bound_s);
  EXPECT_LE(second_wall_time_s, second_duration_upper_bound_s);

  const double second_cpu_time_s = resource_monitor.getLastEpisodeCpuTime();
  EXPECT_DOUBLE_EQ(resource_monitor.getTotalWallTime(),
                   first_wall_time_s + second_wall_time_s);
  EXPECT_DOUBLE_EQ(resource_monitor.getTotalCpuTime(),
                   first_cpu_time_s + second_cpu_time_s);
}

TEST_F(ResourceMonitorTest, StopWithoutStart) {
  resource_monitor.stop();
  EXPECT_FALSE(resource_monitor.isRunning());
  EXPECT_EQ(resource_monitor.getLastEpisodeCpuTime(), 0.0);
  EXPECT_EQ(resource_monitor.getLastEpisodeWallTime(), 0.0);
}

TEST_F(ResourceMonitorTest, MultipleStarts) {
  const std::chrono::milliseconds first_sleep_duration(100);
  const std::chrono::milliseconds second_sleep_duration(50);
  const Timestamp start_time = Time::now();
  resource_monitor.start();
  std::this_thread::sleep_for(first_sleep_duration);
  resource_monitor.start();  // Should have no effect
  std::this_thread::sleep_for(second_sleep_duration);
  resource_monitor.stop();
  const double duration_lower_bound_s =
      time::to_seconds<double>(first_sleep_duration + second_sleep_duration);
  const double duration_upper_bound_s =
      time::to_seconds<double>(Time::now() - start_time);

  const double wall_time_s = resource_monitor.getLastEpisodeWallTime();
  EXPECT_GE(wall_time_s, duration_lower_bound_s);
  EXPECT_LE(wall_time_s, duration_upper_bound_s);
}

TEST_F(ResourceMonitorTest, RamUsage) {
  const auto ram_usage = ResourceMonitor::getCurrentRamUsageInKB();
  ASSERT_TRUE(ram_usage.has_value());  // Check if the optional contains a value
  EXPECT_GT(ram_usage.value(), 0);     // RAM usage should be a positive value
}
}  // namespace wavemap
