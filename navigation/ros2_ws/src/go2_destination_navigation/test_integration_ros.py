"""実機のTopicを使わず、LiDAR通知から統合窓口までのROS通信を確認する。"""

import os
from pathlib import Path
import time

import pytest

rclpy = pytest.importorskip('rclpy')
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header

from go2_perception.lidar_proximity_node import LidarProximity
from destination_node import create_node_class
from map_model import DestinationRegistry
from perception_monitor import PerceptionMonitor


def test_destination_node_can_start_with_real_ros_node():
    rclpy.init(args=[])
    node = None
    try:
        registry = DestinationRegistry(Path(__file__).parent / 'config/destinations.json')
        node = create_node_class()(registry, False)
        assert node.get_name() == 'go2_destination_navigation'
        node.tick()
        assert node.phase == 'idle'
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


def test_lidar_notification_reaches_navigation_monitor_and_sensor_loss_blocks_readiness():
    prefix = f'/test_go2_integration_{os.getpid()}'
    rclpy.init(args=['--ros-args', '-r', 'cloud:=' + prefix + '/cloud',
                    '-r', 'proximity:=' + prefix + '/proximity',
                    '-r', '/navigation/proximity:=' + prefix + '/proximity'])
    source = rclpy.create_node('integration_input')
    lidar = LidarProximity()
    monitor = PerceptionMonitor(source)
    executor = SingleThreadedExecutor()
    executor.add_node(source)
    executor.add_node(lidar)
    publisher = source.create_publisher(PointCloud2, prefix + '/cloud', 10)

    def publish_cloud():
        header = Header(stamp=source.get_clock().now().to_msg(), frame_id='base_link')
        publisher.publish(point_cloud2.create_cloud_xyz32(header,
                          [(1., 0., .2), (1.1, .01, .2), (1.2, -.01, .2)]))

    timer = source.create_timer(.05, publish_cloud)
    try:
        assert monitor.ready_reason() is not None
        deadline = time.monotonic() + 8
        while time.monotonic() < deadline and monitor.ready_reason() is not None:
            executor.spin_once(timeout_sec=.05)
        assert monitor.ready_reason() is None
        assert monitor.proximity['sectors']['front']['near'] is True
        assert monitor.proximity['sectors']['front']['distance_m'] == pytest.approx(1.2, abs=.01)
        source.destroy_timer(timer)
        deadline = time.monotonic() + 3
        while time.monotonic() < deadline and monitor.ready_reason() is None:
            executor.spin_once(timeout_sec=.05)
        assert monitor.ready_reason() is not None
    finally:
        executor.shutdown()
        lidar.destroy_node()
        source.destroy_node()
        rclpy.shutdown()
