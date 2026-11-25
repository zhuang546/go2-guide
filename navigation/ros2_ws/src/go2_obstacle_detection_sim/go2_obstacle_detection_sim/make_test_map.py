"""テスト専用：架空の教室データから仮想スキャン点群(PCD)を作り、go2_perceptionのbuild_mapで地図にする。

本番と同じ「スキャン点群 → build_map → 地図」の流れを、架空のデータで確認するためのもの。
"""

import argparse
from os.path import join
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import numpy as np

from go2_obstacle_detection_sim.classroom import load_world, scan_points
from go2_perception import map_builder

DEFAULT_OUTPUT = "/tmp/go2_obstacle_detection_sim"


def default_world():
    """インストール済みの架空の教室データのパス。"""
    return join(get_package_share_directory("go2_obstacle_detection_sim"),
                "worlds", "test_classroom.yaml")


def write_pcd(path, points):
    """(N, 3)の点をDATA binaryのPCDとして書く。ヘッダーはASCIIのみ使える。"""
    count = len(points)
    header = ("# test-only synthetic scan (not a real classroom)\n"
              "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
              f"WIDTH {count}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n"
              f"POINTS {count}\nDATA binary\n")
    Path(path).write_bytes(header.encode("ascii")
                           + np.asarray(points, dtype="<f4").tobytes())


def make_test_map(world_path, output_dir):
    """仮想スキャン点群と地図を書き出し、地図YAMLのパスを返す。床はz=0。"""
    output = Path(output_dir)
    output.mkdir(parents=True, exist_ok=True)
    name = Path(world_path).stem
    pcd = output / f"{name}.pcd"
    write_pcd(pcd, scan_points(load_world(world_path)))
    # 本番と同じコマンドライン処理（build_map）を通して地図を作る。
    map_builder.main([str(pcd), str(output / name), "--floor-z", "0.0"])
    return output / f"{name}.yaml"


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="テスト専用：架空の教室データから仮想スキャン点群と地図を作る。")
    parser.add_argument("--world", help="教室データ（既定：インストール済みのtest_classroom.yaml）")
    parser.add_argument("--output-dir", default=DEFAULT_OUTPUT, help="出力先のフォルダー")
    args = parser.parse_args(argv)
    make_test_map(args.world or default_world(), args.output_dir)


if __name__ == "__main__":
    main()
