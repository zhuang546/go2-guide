"""実機点群形式・近接通知・時刻差・再解析計算の回帰テスト。"""

from types import SimpleNamespace

import numpy as np
import pytest
import rclpy
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header

from go2_perception.analyze_recording import fit_transform, floor_plane
from go2_perception.lidar_proximity_node import LidarProximity
from go2_perception.pointcloud import read_xyz
from go2_perception.proximity import summarize_proximity


def test_go2_mixed_fields_and_nonfinite_xyz():
    fields = [PointField(name=n, offset=o, datatype=d, count=1)
              for n, o, d in [("x", 0, 7), ("y", 4, 7), ("z", 8, 7), ("ring", 12, 4)]]
    cloud = point_cloud2.create_cloud(Header(), fields, [(1., 0., 0., 1), (float('nan'), 0., 0., 1)])
    assert read_xyz(cloud).tolist() == [[1., 0., 0.]]


def test_proximity_unknown_and_minimum_support():
    result = summarize_proximity(np.empty((0, 3)))
    assert result['front']['near'] is None
    points = np.array([[.1, 0, 0], [2.1, 0, 0], [2.2, 0, 0], [1., 2., 0]])
    result = summarize_proximity(points)
    assert result['front']['distance_m'] == pytest.approx(2.2)
    assert result['front']['near'] is False
    assert result['left']['point_count'] == 1


def test_rigid_fit_and_floor_with_outliers():
    rng = np.random.default_rng(1)
    source = rng.normal(size=(200, 3))
    rotation = np.array([[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]])
    target = source @ rotation.T + [.28, 0, 0]
    fitted_r, fitted_t = fit_transform(source, target)
    np.testing.assert_allclose(fitted_r, rotation, atol=1e-10)
    np.testing.assert_allclose(fitted_t, [.28, 0, 0], atol=1e-10)
    xy = rng.uniform(1, 3, (500, 2))
    floor = np.column_stack([xy, -.365 + .01 * xy[:, 0]])
    floor = np.vstack([floor, [[2, 1, -.22]] * 30])
    assert floor_plane(floor)['z_at_base_origin_m'] == pytest.approx(-.365, abs=.002)


def test_lidar_status_future_clock_tf_failure_and_stale():
    import json
    from time import monotonic
    rclpy.init()
    node = LidarProximity()
    messages = []
    node._publisher = SimpleNamespace(publish=messages.append)
    try:
        node._tick()
        assert json.loads(messages[-1].data)['status'] == 'NO_DATA'
        stamp = node.get_clock().now().to_msg()
        stamp.sec += 2
        cloud = point_cloud2.create_cloud_xyz32(Header(stamp=stamp, frame_id='lidar'),
                                               [[1., 0., 0.], [1.1, 0., 0.], [1.2, 0., 0.], [1., 0., -.365]])
        node._on_cloud(cloud)
        node._tick()
        assert json.loads(messages[-1].data)['status'] == 'TF_UNAVAILABLE'
        transform = TransformStamped()
        transform.header.frame_id, transform.child_frame_id = 'base_link', 'lidar'
        transform.transform.rotation.w = 1.
        node._buffer.set_transform_static(transform, 'test')
        node._processed = float('-inf')
        node._on_cloud(cloud)
        node._tick()
        report = json.loads(messages[-1].data)
        assert report['status'] == 'OK'
        assert report['header_time_status'] == 'FUTURE_UNSYNC'
        assert report['filtered_point_count'] == 3
        assert report['sectors']['front']['near'] is True
        node._received = monotonic() - 1
        node._tick()
        assert json.loads(messages[-1].data)['status'] == 'STALE'
        assert json.loads(messages[-1].data)['sectors'] is None
    finally:
        node.destroy_node()
        rclpy.shutdown()
