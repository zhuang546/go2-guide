#!/usr/bin/env python3
"""Optional PointCloud2 -> LaserScan. An existing cloud-frame -> base_link TF is required."""
import argparse
import os


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cloud-topic', required=True, help='inspect_robot.pyで確認したPointCloud2のトピック')
    parser.add_argument('--scan-topic', default='/scan')
    parser.add_argument('--min-height', type=float, required=True, help='base_link基準で障害物とみなす最小高さm')
    parser.add_argument('--max-height', type=float, required=True, help='base_link基準で障害物とみなす最大高さm')
    parser.add_argument('--range-min', type=float, default=.15, help='base_linkからこれより近い点は使わない（機体自身の点を除く）m')
    args = parser.parse_args()
    import math
    if not all(math.isfinite(v) for v in (args.min_height, args.max_height)) or args.min_height >= args.max_height:
        parser.error('高さの範囲を確認してください')
    if not 0 <= args.range_min < 1.:
        parser.error('--range-minは0以上1未満にしてください')
    cmd = ['ros2', 'run', 'pointcloud_to_laserscan', 'pointcloud_to_laserscan_node', '--ros-args',
           '-r', 'cloud_in:=' + args.cloud_topic, '-r', 'scan:=' + args.scan_topic,
           '-p', 'target_frame:=base_link', '-p', 'min_height:=' + str(args.min_height),
           '-p', 'max_height:=' + str(args.max_height), '-p', 'range_min:=' + str(args.range_min), '-p', 'range_max:=10.0',
           '-p', 'transform_tolerance:=0.1', '-p', 'angle_increment:=0.008726646', '-p', 'use_inf:=true']
    os.execvp(cmd[0], cmd)


if __name__ == '__main__':
    main()
