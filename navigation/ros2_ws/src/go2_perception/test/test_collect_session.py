"""データ収集の候補発見・保存・名前衝突を確認する。"""

import json
from types import SimpleNamespace
from unittest.mock import patch

import pytest
import rclpy
from sensor_msgs.msg import Image
from rclpy.qos import qos_profile_sensor_data

from go2_perception.collect_session import SessionCollector, finite_json, select_inputs, slug


def test_discovery_does_not_assume_topic_names():
    result = select_inputs({'/different/color': ['sensor_msgs/msg/Image'],
                            '/lf/sportmodestate': ['unitree_go/msg/SportModeState']})
    assert result['image'] == ['/different/color']
    assert result['sport_state'] == ['/lf/sportmodestate']
    assert result['cloud'] == []
    assert slug('/a_b') != slug('/a/b')
    assert finite_json({'value': float('nan')}) == {'value': None}


def test_empty_capture_keeps_report_and_physical_unknowns(tmp_path):
    rclpy.init()
    args = SimpleNamespace(no_camera_sdk=True, camera_interface='', mode='survey',
                           base_frame='base_link', truth_distance=None, label='chair', bearing=0,
                           base_height=None, board='8x6', square=.025, notes='', measurements_data={})
    node = SessionCollector(args, tmp_path)
    try:
        result = node.finish()
        assert result['status'] == 'NO_DATA'
        assert result['physical_measurements']['camera_mount_xyz_rpy'] is None
        assert 'camera_calibration' in result['unresolved']
        assert json.loads((tmp_path / 'report.json').read_text())['bag_messages'] == 0
        assert (tmp_path / 'bag/metadata.yaml').exists()
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_optional_interface_copy_failure_does_not_drop_raw_data(tmp_path):
    rclpy.init()
    args = SimpleNamespace(no_camera_sdk=True, camera_interface='', mode='survey',
                           base_frame='base_link', truth_distance=None, label='chair', bearing=0,
                           base_height=None, board='8x6', square=.025, notes='', measurements_data={})
    node = SessionCollector(args, tmp_path)
    node.get_topic_names_and_types = lambda: [('/fixture_image', ['sensor_msgs/msg/Image'])]
    node.get_publishers_info_by_topic = lambda topic: [SimpleNamespace(
        qos_profile=qos_profile_sensor_data, node_namespace='/', node_name='fixture')]
    try:
        with patch('go2_perception.collect_session.get_package_share_directory', side_effect=LookupError('missing share')):
            node.discover()
        node.receive('/fixture_image', Image())
        result = node.finish()
        assert result['recorded']['/fixture_image']['bag_written'] == 1
        assert any(e['stage'] == 'interfaces:sensor_msgs' for e in result['errors'])
    finally:
        node.destroy_node()
        rclpy.shutdown()
