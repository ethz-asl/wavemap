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
  const Timestamp first_start_time = Time::now();
  stopwatch.start();
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  stopwatch.stop();
  const double first_duration_lower_bound = 0.1;
  const double first_duration_upper_bound =
      time::to_seconds<double>(Time::now() - first_start_time);

  const double first_episode_duration = stopwatch.getLastEpisodeDuration();
  EXPECT_GE(first_episode_duration, first_duration_lower_bound);
  EXPECT_LE(first_episode_duration, first_duration_upper_bound);

  const double total_duration = stopwatch.getTotalDuration();
  EXPECT_DOUBLE_EQ(first_episode_duration, total_duration);

  const Timestamp second_start_time = Time::now();
  stopwatch.start();
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  stopwatch.stop();
  const double second_duration_lower_bound = 0.05;
  const double second_duration_upper_bound =
      time::to_seconds<double>(Time::now() - second_start_time);

  const double second_episode_duration = stopwatch.getLastEpisodeDuration();
  EXPECT_GE(second_episode_duration, second_duration_lower_bound);
  EXPECT_LE(second_episode_duration, second_duration_upper_bound);

  EXPECT_DOUBLE_EQ(stopwatch.getTotalDuration(),
                   first_episode_duration + second_episode_duration);
}

TEST_F(StopwatchTest, StopWithoutStart) {
  stopwatch.stop();
  EXPECT_FALSE(stopwatch.isRunning());
  EXPECT_EQ(stopwatch.getLastEpisodeDuration(), 0.0);
  EXPECT_EQ(stopwatch.getTotalDuration(), 0.0);
}

TEST_F(StopwatchTest, MultipleStarts) {
  const Timestamp start_time = Time::now();
  stopwatch.start();
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  stopwatch.start();  // Should have no effect
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  stopwatch.stop();
  const double duration_lower_bound = 0.15;
  const double duration_upper_bound =
      time::to_seconds<double>(Time::now() - start_time);

  const double episode_duration = stopwatch.getLastEpisodeDuration();
  EXPECT_GE(episode_duration, duration_lower_bound);
  EXPECT_LE(episode_duration, duration_upper_bound);
}
}  // namespace wavemap
