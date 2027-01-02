#include <memory>
#include <string>

#include <gtest/gtest.h>
#include <ros/ros.h>
#include <tf2_ros/transform_broadcaster.h>
#include <wavemap_ros_conversions/time_conversions.h>

#include "wavemap_ros/utils/pointcloud_undistorter.h"

namespace wavemap {
class PointcloudUndistorterTest : public ::testing::Test {
 protected:
  // The sensor moves along the x-axis at 1m/s
  const std::string kWorldFrame = "odom";
  const std::string kSensorFrame = "sensor";
  const double kStartTime = 100.0;
  const double kEndTime = 101.0;
  const double kCloudDuration = 0.1;

  std::shared_ptr<TfTransformer> transformer_ =
      std::make_shared<TfTransformer>();

  void SetUp() override {
    tf2_ros::TransformBroadcaster broadcaster;
    const ros::WallTime deadline = ros::WallTime::now() + ros::WallDuration(10);
    do {
      for (const double time : {kStartTime, kEndTime}) {
        geometry_msgs::TransformStamped msg;
        msg.header.stamp = ros::Time(time);
        msg.header.frame_id = kWorldFrame;
        msg.child_frame_id = kSensorFrame;
        msg.transform.translation.x = time - kStartTime;
        msg.transform.rotation.w = 1.0;
        broadcaster.sendTransform(msg);
      }
      ros::WallDuration(0.02).sleep();
    } while (!transformer_->isTransformAvailable(kWorldFrame, kSensorFrame,
                                                 ros::Time(kEndTime)) &&
             ros::WallTime::now() < deadline);
    ASSERT_TRUE(transformer_->isTransformAvailable(kWorldFrame, kSensorFrame,
                                                   ros::Time(kEndTime)));
  }

  // Create a pointcloud by observing the world's origin at regular intervals
  undistortion::StampedPointcloud createPointcloud(double start_time) const {
    constexpr int kNumPoints = 11;
    undistortion::StampedPointcloud pointcloud{
        convert::rosTimeToNanoSeconds(ros::Time(start_time)), kSensorFrame,
        kNumPoints};
    for (int idx = 0; idx < kNumPoints; ++idx) {
      const double time_offset = kCloudDuration * idx / (kNumPoints - 1);
      const double t_W_C_x = start_time + time_offset - kStartTime;
      pointcloud.emplace(-t_W_C_x, 0.f, 0.f,
                         static_cast<uint32_t>(time_offset * 1e9));
    }
    return pointcloud;
  }
};

TEST_F(PointcloudUndistorterTest, CompensateMotion) {
  for (const int num_intervals : {1, 2, 3, 100}) {
    PointcloudUndistorter undistorter(transformer_, num_intervals);
    auto pointcloud = createPointcloud(100.5);
    PosedPointcloud<> undistorted_pointcloud;
    ASSERT_EQ(undistorter.undistortPointcloud(
                  pointcloud, undistorted_pointcloud, kWorldFrame),
              PointcloudUndistorter::Result::kSuccess);
    ASSERT_EQ(undistorted_pointcloud.size(), pointcloud.getPoints().size());
    for (const Point3D& W_point : undistorted_pointcloud.getPointsGlobal()) {
      EXPECT_NEAR(W_point.norm(), 0.f, 1e-4f)
          << "When using " << num_intervals << " intervals";
    }
  }
}

TEST_F(PointcloudUndistorterTest, SupportPointsWithIdenticalStamps) {
  PointcloudUndistorter undistorter(transformer_, 100);
  undistortion::StampedPointcloud pointcloud{
      convert::rosTimeToNanoSeconds(ros::Time(100.5)), kSensorFrame, 2};
  pointcloud.emplace(-0.5f, 0.f, 0.f, 0);
  pointcloud.emplace(-0.5f, 0.f, 0.f, 0);
  PosedPointcloud<> undistorted_pointcloud;
  ASSERT_EQ(undistorter.undistortPointcloud(pointcloud, undistorted_pointcloud,
                                            kWorldFrame),
            PointcloudUndistorter::Result::kSuccess);
  for (const Point3D& W_point : undistorted_pointcloud.getPointsGlobal()) {
    EXPECT_NEAR(W_point.norm(), 0.f, 1e-4f);
  }
}

TEST_F(PointcloudUndistorterTest, DistinguishFutureFromExpiredPointclouds) {
  PointcloudUndistorter undistorter(transformer_, 100);
  PosedPointcloud<> undistorted_pointcloud;

  // The TFs have not caught up with the pointcloud yet, so it can be retried
  for (const double start_time : {kEndTime - 0.05, kEndTime + 1.0}) {
    auto pointcloud = createPointcloud(start_time);
    EXPECT_EQ(undistorter.undistortPointcloud(
                  pointcloud, undistorted_pointcloud, kWorldFrame),
              PointcloudUndistorter::Result::kEndTimeNotInTfBuffer);
  }

  // The TFs at the start of the pointcloud are no longer available
  auto pointcloud = createPointcloud(kStartTime - 0.05);
  EXPECT_EQ(undistorter.undistortPointcloud(pointcloud, undistorted_pointcloud,
                                            kWorldFrame),
            PointcloudUndistorter::Result::kStartTimeNotInTfBuffer);
}
}  // namespace wavemap
