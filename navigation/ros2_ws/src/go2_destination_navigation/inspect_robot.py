#!/usr/bin/env python3
"""Read-only ROS graph report; never publishes motion commands or changes robot state."""
import json
import time


def main():
    import rclpy
    from rclpy.action import get_action_names_and_types
    rclpy.init()
    node = rclpy.create_node('go2_navigation_inspection')
    try:
        end = time.monotonic() + 3
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.1)
        topics = node.get_topic_names_and_types()
        data = {
            'robot_commands_sent': False,
            'topics': dict(topics),
            'actions': dict(get_action_names_and_types(node)),
            'services': dict(node.get_service_names_and_types()),
            'navigation_related': {name: types for name, types in topics if any(t in name.lower() for t in ('slam', 'qt_', 'nav', 'odom', 'scan', 'lidar', 'sport', 'tf'))},
        }
        print(json.dumps(data, ensure_ascii=False, indent=2))
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
