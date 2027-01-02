#include <cstdint>
#include <string>

#include <gtest/gtest.h>

#include "wavemap_ros/test/ros_test_base.h"
#include "wavemap_ros/utils/pointcloud_undistortion.h"

namespace wavemap {
class PointcloudUndistortionTest : public RosTestBase {
 protected:
  // The sensor moves along the x-axis at 1m/s
  const std::string kSensorFrame = "sensor";
  const double kStartTime = 100.0;
  const double kEndTime = 101.0;
  const double kCloudDuration = 0.1;

  TfTransformer transformer_{node_, /*listen_to_tf=*/false};

  void SetUp() override {
    for (const double time : {kStartTime, kEndTime}) {
      addPose(transformer_, kSensorFrame, time,
              {static_cast<FloatingPoint>(time - kStartTime), 0.f, 0.f});
    }
  }

  // Create a pointcloud by observing the world's origin at regular intervals
  undistortion::StampedPointcloud createPointcloud(double start_time) const {
    constexpr int kNumPoints = 11;
    undistortion::StampedPointcloud pointcloud{
        static_cast<uint64_t>(start_time * 1e9), kSensorFrame, kNumPoints};
    for (int idx = 0; idx < kNumPoints; ++idx) {
      const double time_offset = kCloudDuration * idx / (kNumPoints - 1);
      const double t_W_C_x = start_time + time_offset - kStartTime;
      pointcloud.emplace(-t_W_C_x, 0.f, 0.f,
                         static_cast<uint32_t>(time_offset * 1e9));
    }
    return pointcloud;
  }
};

TEST_F(PointcloudUndistortionTest, CompensateMotion) {
  for (const int num_intervals : {1, 2, 3, 100}) {
    auto pointcloud = createPointcloud(100.5);
    const auto undistorted_pointcloud = undistortPointcloud(
        transformer_, pointcloud, kWorldFrame, num_intervals);
    ASSERT_TRUE(undistorted_pointcloud);
    ASSERT_EQ(undistorted_pointcloud->size(), pointcloud.getPoints().size());
    for (const Point3D& W_point : undistorted_pointcloud->getPointsGlobal()) {
      EXPECT_NEAR(W_point.norm(), 0.f, 1e-4f)
          << "When using " << num_intervals << " intervals";
    }
  }
}

TEST_F(PointcloudUndistortionTest, SupportPointsWithIdenticalStamps) {
  undistortion::StampedPointcloud pointcloud{static_cast<uint64_t>(100.5 * 1e9),
                                             kSensorFrame, 2};
  pointcloud.emplace(-0.5f, 0.f, 0.f, 0);
  pointcloud.emplace(-0.5f, 0.f, 0.f, 0);
  const auto undistorted_pointcloud =
      undistortPointcloud(transformer_, pointcloud, kWorldFrame, 100);
  ASSERT_TRUE(undistorted_pointcloud);
  ASSERT_EQ(undistorted_pointcloud->size(), 2);
  for (const Point3D& W_point : undistorted_pointcloud->getPointsGlobal()) {
    EXPECT_NEAR(W_point.norm(), 0.f, 1e-4f);
  }
}

TEST_F(PointcloudUndistortionTest, RequirePosesForWholePointcloud) {
  // The sensor's pose is missing at the start, at the end or everywhere
  for (const double start_time :
       {kStartTime - 0.05, kEndTime - 0.05, kEndTime + 1.0}) {
    auto pointcloud = createPointcloud(start_time);
    EXPECT_FALSE(
        undistortPointcloud(transformer_, pointcloud, kWorldFrame, 100))
        << "For a pointcloud that starts at " << start_time << "s";
  }
}
}  // namespace wavemap
