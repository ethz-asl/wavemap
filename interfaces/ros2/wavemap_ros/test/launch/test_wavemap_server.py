"""Check that the launched server builds a map from live TFs and pointclouds."""

import time
import unittest

from ament_index_python.packages import get_package_share_path
from geometry_msgs.msg import TransformStamped
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch_testing.actions import ReadyToTest
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from tf2_ros import TransformBroadcaster
from wavemap_msgs.msg import Map


def generate_test_description():
    package_path = get_package_share_path("wavemap_ros")
    server = IncludeLaunchDescription(
        str(package_path / "launch" / "wavemap_server.launch.xml"),
        launch_arguments={
            "config_file":
            str(package_path / "config" / "wavemap_ouster_os0.yaml")
        }.items())
    return LaunchDescription([server, ReadyToTest()])


class TestWavemapServer(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = rclpy.create_node("test_wavemap_server")
        self.tf_broadcaster = TransformBroadcaster(self.node)
        self.pointcloud_pub = self.node.create_publisher(
            PointCloud2, "/ouster/points", qos_profile_sensor_data)

    def tearDown(self):
        self.node.destroy_node()

    def publish_pose(self):
        transform = TransformStamped()
        transform.header.stamp = self.node.get_clock().now().to_msg()
        transform.header.frame_id = "odom"
        transform.child_frame_id = "os_sensor"
        transform.transform.rotation.w = 1.0
        self.tf_broadcaster.sendTransform(transform)

    def publish_pointcloud(self):
        """Publish a scan in which all points are 5m away from the sensor."""
        azimuths, elevations = np.meshgrid(
            np.linspace(-np.pi, np.pi, 1024, endpoint=False),
            np.radians(np.linspace(-45, 45, 128)))
        points = np.zeros(azimuths.size,
                          dtype=[("x", np.float32), ("y", np.float32),
                                 ("z", np.float32), ("t", np.uint32)])
        points["x"] = 5 * (np.cos(elevations) * np.cos(azimuths)).ravel()
        points["y"] = 5 * (np.cos(elevations) * np.sin(azimuths)).ravel()
        points["z"] = 5 * np.sin(elevations).ravel()
        points["t"] = np.linspace(0, 99e6, points.size)

        msg = point_cloud2.create_cloud(
            header=PointCloud2().header,
            fields=[
                PointField(name=name,
                           offset=4 * idx,
                           datatype=PointField.UINT32
                           if name == "t" else PointField.FLOAT32,
                           count=1) for idx, name in enumerate("xyzt")
            ],
            points=points)
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = "os_sensor"
        self.pointcloud_pub.publish(msg)

    def test_publishes_map(self):
        received_blocks = []
        self.node.create_subscription(
            Map, "/wavemap/map", lambda msg: received_blocks.extend(
                block for octree in msg.hashed_wavelet_octree
                for block in octree.blocks), 10)
        self.node.create_timer(0.02, self.publish_pose)
        self.node.create_timer(0.1, self.publish_pointcloud)

        deadline = time.monotonic() + 30
        while not received_blocks and time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        self.assertTrue(received_blocks)
