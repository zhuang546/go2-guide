"""収集済みbagを読み取り、LiDAR変換・床・時刻差を再検証する。指令は再生しない。"""

import argparse
import json
from pathlib import Path

import numpy as np
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
import rosbag2_py
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2

from go2_perception.geometry import crop_obstacles, transform_points
from go2_perception.pointcloud import read_xyz
from go2_perception.proximity import summarize_proximity


def fit_transform(source, target):
    """同一点の対応からsource→targetの剛体変換を求める。"""
    x, y = np.asarray(source, dtype=float), np.asarray(target, dtype=float)
    a, b = x.mean(axis=0), y.mean(axis=0)
    u, _, vt = np.linalg.svd((x - a).T @ (y - b))
    rotation = vt.T @ u.T
    if np.linalg.det(rotation) < 0:
        vt[-1] *= -1
        rotation = vt.T @ u.T
    return rotation, b - rotation @ a


def floor_plane(points):
    """平坦な床候補をRANSACで推定する。床段差や機体取付位置の実測ではない。"""
    p = np.asarray(points)
    p = p[(p[:, 2] > -0.60) & (p[:, 2] < -0.20)
          & (np.hypot(p[:, 0], p[:, 1]) > 0.6)]
    if len(p) < 100:
        return None
    rng = np.random.default_rng(11)
    if len(p) > 12000:
        p = p[rng.choice(len(p), 12000, replace=False)]
    best = np.zeros(len(p), dtype=bool)
    design = np.column_stack([p[:, :2], np.ones(len(p))])
    for _ in range(40):
        indices = rng.choice(len(p), 3, replace=False)
        if np.linalg.matrix_rank(design[indices]) < 3:
            continue
        abc = np.linalg.solve(design[indices], p[indices, 2])
        if np.linalg.norm(abc[:2]) > 0.1:
            continue
        inside = np.abs(design @ abc - p[:, 2]) < 0.01
        if inside.sum() > best.sum():
            best = inside
    if best.sum() < 100:
        return None
    abc = np.linalg.lstsq(design[best], p[best, 2], rcond=None)[0]
    return {"z_at_base_origin_m": float(abc[2]),
            "tilt_deg": float(np.degrees(np.arctan(np.linalg.norm(abc[:2])))),
            "inliers": int(best.sum()), "candidate_samples": len(p)}


def analyze(session):
    session = Path(session)
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(session / "bag"), storage_id="sqlite3"),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    topics = ["/utlidar/cloud", "/utlidar/cloud_base", "/utlidar/robot_odom"]
    reader.set_filter(rosbag2_py.StorageFilter(topics=topics))
    pending, source, target, raw_samples = {}, [], [], []
    age, counts, twists, heights = {t: [] for t in topics}, dict.fromkeys(topics, 0), [], []
    total_matches = 0
    fields = None
    while reader.has_next():
        topic, data, received = reader.read_next()
        cls = Odometry if topic.endswith("robot_odom") else PointCloud2
        message = deserialize_message(data, cls)
        stamp = message.header.stamp.sec * 10**9 + message.header.stamp.nanosec
        counts[topic] += 1
        age[topic].append((received - stamp) / 1e9)
        if cls is Odometry:
            t = message.twist.twist
            twists.append([t.linear.x, t.linear.y, t.angular.z])
            heights.append(message.pose.pose.position.z)
            continue
        p = point_cloud2.read_points(message, skip_nans=True).reshape(-1)
        if topic == "/utlidar/cloud":
            fields = [{"name": f.name, "datatype": f.datatype, "offset": f.offset} for f in message.fields]
            raw_samples.append(np.column_stack([p[n][::32] for n in ("x", "y", "z")]))
        pair = pending.setdefault(stamp, {})
        pair[topic] = p
        if len(pair) == 2:
            raw, base = pair[topics[0]], pair[topics[1]]
            _, i, j = np.intersect1d(raw["time"], base["time"], return_indices=True)
            same = (raw["ring"][i] == base["ring"][j]) & (raw["intensity"][i] == base["intensity"][j])
            i, j = i[same], j[same]
            total_matches += len(i)
            # 各スキャンから広く採り、全フレームの対応を用いつつメモリーを制限する。
            keep = np.arange(0, len(i), max(1, len(i) // 200))
            source.append(np.column_stack([raw[n][i[keep]] for n in ("x", "y", "z")]))
            target.append(np.column_stack([base[n][j[keep]] for n in ("x", "y", "z")]))
            del pending[stamp]
        if len(pending) > 30:
            del pending[min(pending)]
    if not source:
        raise ValueError("同じheader時刻のcloud/cloud_base対応がありません。")
    x, y = np.vstack(source), np.vstack(target)
    rotation, translation = fit_transform(x, y)
    residual = np.linalg.norm(transform_points(x, rotation, translation) - y, axis=1)
    raw_base = transform_points(np.vstack(raw_samples), rotation, translation)
    report = {"session": session.name, "counts": counts, "cloud_fields": fields,
              "matched_pairs_total": total_matches, "fitted_pairs_sampled": len(x),
              "lidar_to_base": {"rotation": rotation.tolist(), "translation_m": translation.tolist(),
                                 "rms_residual_m": float(np.sqrt(np.mean(residual ** 2))),
                                 "max_sampled_residual_m": float(residual.max())},
              "floor": floor_plane(raw_base),
              "received_minus_header_sec_percentiles_0_50_95_100": {
                  k: np.percentile(v, [0, 50, 95, 100]).tolist() for k, v in age.items() if v},
              "odom_z_median_m": float(np.median(heights)),
              "absolute_twist_p95": np.percentile(np.abs(twists), 95, axis=0).tolist(),
              "limitations": ["stationary_sessions_only", "no_camera_calibration", "no_manual_distance_truth",
                              "inferred_internal_transform_not_physical_mount_measurement"]}
    report["lidar_proximity_replay"] = replay_proximity(session, rotation, translation)
    return report


def replay_proximity(session, rotation, translation):
    """同じ近接ロジックを全rawスキャンで検証する。既知の距離真値との比較ではない。"""
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(session / "bag"), storage_id="sqlite3"),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    reader.set_filter(rosbag2_py.StorageFilter(topics=["/utlidar/cloud"]))
    distances, frames = [], 0
    while reader.has_next():
        _, data, _ = reader.read_next()
        message = deserialize_message(data, PointCloud2)
        points = transform_points(read_xyz(message), rotation, translation)
        points = crop_obstacles(points, -0.26, 0.60, 5., (-.4, .4, -.2, .2))
        distance = summarize_proximity(points)["front"]["distance_m"]
        frames += 1
        if distance is not None:
            distances.append(distance)
    return {"frames": frames, "front_observed_frames": len(distances),
            "front_distance_percentiles_0_50_95_100_m":
                np.percentile(distances, [0, 50, 95, 100]).tolist() if distances else None}


def main(argv=None):
    parser = argparse.ArgumentParser(description="収集bagのLiDAR変換・床・クロック差をオフライン検証")
    parser.add_argument("sessions", nargs="+")
    parser.add_argument("--output", required=True)
    args = parser.parse_args(argv)
    reports = [analyze(s) for s in args.sessions]
    Path(args.output).write_text(json.dumps(reports, indent=2) + "\n", encoding="utf-8")
    for r in reports:
        print(r["session"], "pairs", r["matched_pairs_total"], "floor", r["floor"],
              "max_residual_m", r["lidar_to_base"]["max_sampled_residual_m"])


if __name__ == "__main__":
    main()
