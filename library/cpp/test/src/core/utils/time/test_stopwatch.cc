#include <chrono>
#include <thread>

#include <gtest/gtest.h>

#include "wavemap/core/utils/time/stopwatch.h"
#include "wavemap/core/utils/time/time.h"

namespace wavemap {
class StopwatchTest : public ::testing::Test {
 protected:
  Stopwatch stopwatch;
};

TEST_F(StopwatchTest, InitialState) {
  EXPECT_FALSE(stopwatch.isRunning());
  EXPECT_EQ(stopwatch.getLastEpisodeDuration(), 0.0);
  EXPECT_EQ(stopwatch.getTotalDuration(), 0.0);
}

TEST_F(StopwatchTest, Start) {
  stopwatch.start();
  EXPECT_TRUE(stopwatch.isRunning());
}

TEST_F(StopwatchTest, Stop) {
  stopwatch.start();
  stopwatch.stop();
  EXPECT_FALSE(stopwatch.isRunning());
}

TEST_F(StopwatchTest, Reset) {
  stopwatch.start();
  std::this_thread::sleep_for(std::chrono::milliseconds(1));
  stopwatch.stop();

  stopwatch.reset();
  EXPECT_FALSE(stopwatch.isRunning());
  EXPECT_EQ(stopwatch.getLastEpisodeDuration(), 0.0);
  EXPECT_EQ(stopwatch.getTotalDuration(), 0.0);
}

TEST_F(StopwatchTest, DurationTracking) {
  const std::chrono::milliseconds first_sleep_duration(100);
  const Timestamp first_start_time = Time::now();
  stopwatch.start();
  std::this_thread::sleep_for(first_sleep_duration);
  stopwatch.stop();
  const double first_duration_lower_bound_s =
      time::to_seconds<double>(first_sleep_duration);
  const double first_duration_upper_bound_s =
      time::to_seconds<double>(Time::now() - first_start_time);

  const double first_episode_duration_s = stopwatch.getLastEpisodeDuration();
  EXPECT_GE(first_episode_duration_s, first_duration_lower_bound_s);
  EXPECT_LE(first_episode_duration_s, first_duration_upper_bound_s);

  const double total_duration_s = stopwatch.getTotalDuration();
  EXPECT_DOUBLE_EQ(first_episode_duration_s, total_duration_s);

  const std::chrono::milliseconds second_sleep_duration(50);
  const Timestamp second_start_time = Time::now();
  stopwatch.start();
  std::this_thread::sleep_for(second_sleep_duration);
  stopwatch.stop();
  const double second_duration_lower_bound_s =
      time::to_seconds<double>(second_sleep_duration);
  const double second_duration_upper_bound_s =
      time::to_seconds<double>(Time::now() - second_start_time);

  const double second_episode_duration_s = stopwatch.getLastEpisodeDuration();
  EXPECT_GE(second_episode_duration_s, second_duration_lower_bound_s);
  EXPECT_LE(second_episode_duration_s, second_duration_upper_bound_s);

  EXPECT_DOUBLE_EQ(stopwatch.getTotalDuration(),
                   first_episode_duration_s + second_episode_duration_s);
}

TEST_F(StopwatchTest, StopWithoutStart) {
  stopwatch.stop();
  EXPECT_FALSE(stopwatch.isRunning());
  EXPECT_EQ(stopwatch.getLastEpisodeDuration(), 0.0);
  EXPECT_EQ(stopwatch.getTotalDuration(), 0.0);
}

TEST_F(StopwatchTest, MultipleStarts) {
  const std::chrono::milliseconds first_sleep_duration(100);
  const std::chrono::milliseconds second_sleep_duration(50);
  const Timestamp start_time = Time::now();
  stopwatch.start();
  std::this_thread::sleep_for(first_sleep_duration);
  stopwatch.start();  // Should have no effect
  std::this_thread::sleep_for(second_sleep_duration);
  stopwatch.stop();
  const double duration_lower_bound_s =
      time::to_seconds<double>(first_sleep_duration + second_sleep_duration);
  const double duration_upper_bound_s =
      time::to_seconds<double>(Time::now() - start_time);

  const double episode_duration_s = stopwatch.getLastEpisodeDuration();
  EXPECT_GE(episode_duration_s, duration_lower_bound_s);
  EXPECT_LE(episode_duration_s, duration_upper_bound_s);
}
}  // namespace wavemap
