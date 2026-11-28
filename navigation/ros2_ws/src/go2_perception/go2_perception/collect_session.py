"""実機データを受動収集し、再解析できるbag・設定・診断を一括保存する。"""

import argparse
from collections import Counter
from datetime import datetime, timezone
import hashlib
import importlib.util
import importlib.metadata
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tarfile
from time import monotonic

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import serialize_message
from rclpy.time import Time
from rcl_interfaces.srv import GetParameters, ListParameters
from rosidl_runtime_py.convert import message_to_ordereddict
from rosidl_runtime_py.utilities import get_message
from tf2_ros import Buffer, TransformListener
import yaml

from go2_perception.pointcloud import read_xyz
from go2_perception.geometry import quaternion_matrix, transform_points
from go2_perception.sport_motion import PoseVelocity

# 授業のネイティブTopicと、知覚/ナビゲーションの入力を型で発見する。
TYPES = {
    "sensor_msgs/msg/Image", "sensor_msgs/msg/CompressedImage", "sensor_msgs/msg/CameraInfo",
    "sensor_msgs/msg/PointCloud2", "sensor_msgs/msg/LaserScan", "sensor_msgs/msg/Imu",
    "nav_msgs/msg/Odometry", "nav_msgs/msg/Path", "nav_msgs/msg/OccupancyGrid",
    "geometry_msgs/msg/Twist", "geometry_msgs/msg/TwistStamped", "tf2_msgs/msg/TFMessage",
    "unitree_go/msg/SportModeState", "unitree_go/msg/LowState", "unitree_api/msg/Request",
    "unitree_api/msg/Response", "action_msgs/msg/GoalStatusArray", "nav2_msgs/msg/BehaviorTreeLog",
    "nav2_msgs/action/NavigateToPose_FeedbackMessage",
    # SDKのVideoClientはROSと同じプロセスで失敗した(2026-11-18)。前方映像の原データもbagに残す。
    "unitree_go/msg/Go2FrontVideoData",
}
OUTPUT_TOPICS = {"/navigation/obstacle_event", "/navigation/obstacle_measurements",
                 "/navigation/navigation_state", "/navigation/turn_direction", "/navigation/proximity",
                 "/navigation/detections", "/navigation/guide_event", "/navigation/hold",
                 "/navigation/obstacle_guard", "/navigation/builtin_avoid"}


def slug(topic):
    return topic.strip("/").replace("/", "_") + "_" + hashlib.sha256(topic.encode()).hexdigest()[:8]


def write_json(path, data):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf-8")


def finite_json(value):
    """サンプルのNaNやNumPy値で、収集全体の保存を失敗させない。"""
    if isinstance(value, dict):
        return {k: finite_json(v) for k, v in value.items()}
    if isinstance(value, (list, tuple, np.ndarray)):
        return [finite_json(v) for v in value]
    if isinstance(value, np.generic):
        return finite_json(value.item())
    if isinstance(value, float) and not math.isfinite(value):
        return None
    return value


def select_inputs(topics):
    """候補を返す。複数候補や未受信を確定済み校正と取り違えない。"""
    names = {
        "image": "sensor_msgs/msg/Image", "camera_info": "sensor_msgs/msg/CameraInfo",
        "cloud": "sensor_msgs/msg/PointCloud2", "odom": "nav_msgs/msg/Odometry",
        "sport_state": "unitree_go/msg/SportModeState", "sport_request": "unitree_api/msg/Request",
        "plan": "nav_msgs/msg/Path",
    }
    return {key: sorted(n for n, ts in topics.items() if kind in ts) for key, kind in names.items()}


def capture_command(output, name, command, timeout=3):
    """環境の読み取りだけを行い、失敗/timeoutも結果として保存する。"""
    try:
        r = subprocess.run(command, capture_output=True, text=True, timeout=timeout)
        value = {"command": command, "returncode": r.returncode, "stdout": r.stdout, "stderr": r.stderr}
    except (OSError, subprocess.TimeoutExpired) as error:
        value = {"command": command, "error": str(error)}
    write_json(output / "environment" / (name + ".json"), value)


class SessionCollector(Node):
    def __init__(self, args, output):
        super().__init__("go2_session_collector")
        self.args, self.output = args, output
        self.started = monotonic()
        self.topics, self.records, self.errors = {}, {}, []
        self.subscriptions_by_topic, self.last = {}, {}
        self.counts = Counter()
        self.parameter_clients, self.pending_parameters = [], set()
        self.list_clients = {}
        self.parameter_nodes = set()
        self.interface_packages = set()
        self.sport = PoseVelocity()
        self._camera_process = None
        self._camera_log = None
        self._camera_attempted = False
        self._buffer = Buffer()
        self._listener = TransformListener(self._buffer, self)
        self.writer = None
        try:
            import rosbag2_py
            self._bag_module = rosbag2_py
            self.writer = rosbag2_py.SequentialWriter()
            self.writer.open(rosbag2_py.StorageOptions(uri=str(output / "bag"), storage_id="sqlite3"),
                             rosbag2_py.ConverterOptions("cdr", "cdr"))
        except Exception as error:
            self.errors.append({"stage": "bag_open", "error": str(error)})
        self.create_timer(0.5, self.discover)
        self.discover()

    def error(self, stage, error):
        value = {"stage": stage, "error": str(error)}
        if value not in self.errors:
            self.errors.append(value)

    def discover(self):
        self.topics = dict(self.get_topic_names_and_types())
        for topic, kinds in self.topics.items():
            if topic in self.subscriptions_by_topic or len(kinds) != 1:
                continue
            kind = kinds[0]
            if kind not in TYPES and topic not in OUTPUT_TOPICS:
                continue
            try:
                cls = get_message(kind)
                publishers = self.get_publishers_info_by_topic(topic)
                if not publishers:
                    continue
                transient = all(p.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL for p in publishers)
                reliable = all(p.qos_profile.reliability == ReliabilityPolicy.RELIABLE for p in publishers)
                qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=100,
                                 reliability=ReliabilityPolicy.RELIABLE if reliable else ReliabilityPolicy.BEST_EFFORT,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL if transient else DurabilityPolicy.VOLATILE)
                record = {"type": kind, "received": 0, "bag_written": 0,
                          "publishers": [{"node": p.node_namespace + "/" + p.node_name,
                                          "qos": str(p.qos_profile)} for p in publishers],
                          "durability": "transient_local" if transient else "volatile",
                          "reliability": "reliable" if reliable else "best_effort"}
                self.records[topic] = record
                write_json(self.output / "schemas" / (slug(topic) + ".json"),
                           {"type": kind, "fields": cls.get_fields_and_field_types()})
                package = kind.split("/")[0]
                if package not in self.interface_packages:
                    try:
                        share = Path(get_package_share_directory(package))
                        for category in ("msg", "srv", "action"):
                            for definition in (share / category).glob("*"):
                                if definition.suffix in {".msg", ".idl", ".srv", ".action"}:
                                    target = self.output / "interfaces" / package / category / definition.name
                                    target.parent.mkdir(parents=True, exist_ok=True)
                                    shutil.copyfile(definition, target)
                    except Exception as error:
                        self.error("interfaces:" + package, error)
                    self.interface_packages.add(package)
                if self.writer:
                    self.writer.create_topic(self._bag_module.TopicMetadata(
                        name=topic, type=kind, serialization_format="cdr"))
                sub = self.create_subscription(cls, topic, lambda m, t=topic: self.receive(t, m), qos)
                self.subscriptions_by_topic[topic] = sub
            except Exception as error:
                self.error("subscribe:" + topic, error)
        self.discover_parameters()
        if monotonic() - self.started > 5:
            self.start_camera_if_needed()

    def discover_parameters(self):
        # 取得要求は非同期に送る。応答しないnodeがあっても収集を止めない。
        for name, namespace in self.get_node_names_and_namespaces():
            full = namespace.rstrip("/") + "/" + name
            if full in self.parameter_nodes or name == self.get_name():
                continue
            if full not in self.list_clients:
                self.list_clients[full] = self.create_client(ListParameters, full + "/list_parameters")
            client = self.list_clients[full]
            if not client.service_is_ready():
                continue
            self.parameter_nodes.add(full)
            self.pending_parameters.add(full)
            future = client.call_async(ListParameters.Request())
            future.add_done_callback(lambda f, n=full: self._parameter_names(n, f))

    def _parameter_names(self, name, future):
        try:
            names = future.result().result.names
            client = self.create_client(GetParameters, name + "/get_parameters")
            self.parameter_clients.append(client)
            request = GetParameters.Request(names=names)
            client.call_async(request).add_done_callback(lambda f, n=name, keys=names: self._parameter_values(n, keys, f))
        except Exception as error:
            self.error("parameters:" + name, error)
            self.pending_parameters.discard(name)

    def _parameter_values(self, name, names, future):
        try:
            values = future.result().values
            write_json(self.output / "parameters" / (slug(name) + ".json"),
                       {"node": name, "parameters": {k: message_to_ordereddict(v) for k, v in zip(names, values)}})
        except Exception as error:
            self.error("parameters:" + name, error)
        self.pending_parameters.discard(name)

    def start_camera_if_needed(self):
        if self._camera_attempted or self.args.no_camera_sdk:
            return
        if any(r["type"] == "sensor_msgs/msg/Image" and r["received"] for r in self.records.values()):
            return
        self._camera_attempted = True
        interface = self.args.camera_interface or configured_interface()
        try:
            available = importlib.util.find_spec("unitree_sdk2py") is not None
        except (ImportError, ValueError):
            available = False
        if not available or not interface:
            self.error("camera_sdk", "SDKまたはNIC設定がありません。画像Topicは引き続き探索します。")
            return
        self._camera_log = (self.output / "camera_sdk.log").open("w", encoding="utf-8")
        command = [sys.executable, "-c", "from go2_perception.camera_bridge import main; main()",
                   "--ros-args", "-p", "network_interface:=" + interface,
                   "-r", "image:=/camera/image_raw", "-r", "camera_info:=/camera/camera_info"]
        self._camera_process = subprocess.Popen(command, stdout=self._camera_log, stderr=subprocess.STDOUT)

    def receive(self, topic, message):
        now = self.get_clock().now().nanoseconds
        record = self.records[topic]
        record["received"] += 1
        record.setdefault("first_received_ns", now)
        record["last_received_ns"] = now
        self.counts[record["type"]] += 1
        self.last[topic] = message
        if self.writer:
            try:
                self.writer.write(topic, serialize_message(message), now)
                record["bag_written"] += 1
            except Exception as error:
                self.error("bag_write:" + topic, error)
        if record["type"] == "unitree_go/msg/SportModeState":
            try:
                self.sport.update(float(message.position[0]), float(message.position[1]),
                                  float(message.imu_state.rpy[2]), now / 1e9)
            except (AttributeError, ValueError, IndexError) as error:
                self.error("sport_pose", error)
        # 校正用画像も自動保存し、未校正のbagから後日計算できるようにする。
        image_type = record["type"] in ("sensor_msgs/msg/Image", "sensor_msgs/msg/CompressedImage")
        interval = 0.5 if self.args.mode == "calibration" else 5.0
        if image_type and now / 1e9 - record.get("last_image_sec", float("-inf")) >= interval:
            record["last_image_sec"] = now / 1e9
            self.save_image(topic, message, record["type"], now)

    def save_image(self, topic, message, kind, stamp):
        try:
            import cv2
            from go2_perception.detection import image_to_bgr
            if kind == "sensor_msgs/msg/CompressedImage":
                image = cv2.imdecode(np.frombuffer(message.data, dtype=np.uint8), cv2.IMREAD_COLOR)
            else:
                image = image_to_bgr(message.encoding, message.height, message.width, message.step, message.data)
            if image is not None:
                folder = self.output / "images" / slug(topic)
                folder.mkdir(parents=True, exist_ok=True)
                if not cv2.imwrite(str(folder / f"{stamp}.png"), image):
                    self.error("image:" + topic, "画像を保存できませんでした。bagの原本は保持します。")
        except Exception as error:
            self.error("image:" + topic, error)

    def finish(self, interrupted=False):
        if self._camera_process:
            self._camera_process.terminate()
            try:
                self._camera_process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                self._camera_process.kill()
                self._camera_process.wait()
            self._camera_log.close()
        # writerを閉じてmetadata.yamlを確定させてから圧縮する。
        self.writer = None
        for topic, message in self.last.items():
            try:
                sample = finite_json(message_to_ordereddict(message, truncate_length=32))
                write_json(self.output / "samples" / (slug(topic) + ".json"), sample)
                if self.records[topic]["type"] == "sensor_msgs/msg/PointCloud2":
                    xyz = read_xyz(message)
                    np.savez_compressed(self.output / (slug(topic) + "_raw.npz"), xyz=xyz)
                    tf = self._buffer.lookup_transform(self.args.base_frame, message.header.frame_id, Time())
                    t, q = tf.transform.translation, tf.transform.rotation
                    xyz = transform_points(xyz, quaternion_matrix(q.x, q.y, q.z, q.w), (t.x, t.y, t.z))
                    np.savez_compressed(self.output / (slug(topic) + "_base.npz"), xyz=xyz)
            except Exception as error:
                self.error("sample:" + topic, error)
        (self.output / "tf_frames.yaml").write_text(self._buffer.all_frames_as_yaml(), encoding="utf-8")
        replay = {t: {"reliability": r["reliability"], "durability": r["durability"],
                       "history": "keep_last", "depth": 100} for t, r in self.records.items()}
        (self.output / "replay_qos.yaml").write_text(yaml.safe_dump(replay), encoding="utf-8")
        notes = {"truth_distance_m": self.args.truth_distance, "label": self.args.label,
                 "bearing_deg": self.args.bearing, "base_frame": self.args.base_frame,
                 "base_height_m": self.args.base_height, "board_inner_corners": self.args.board,
                 "board_square_m": self.args.square, "camera_mount_xyz_rpy": None,
                 "lidar_mount_xyz_rpy": None, "notes": self.args.notes}
        notes.update(self.args.measurements_data)
        (self.output / "field_notes.yaml").write_text(yaml.safe_dump(notes, allow_unicode=True), encoding="utf-8")
        calibration = [t for t, m in self.last.items() if self.records[t]["type"] == "sensor_msgs/msg/CameraInfo"
                       and m.k[0] > 0 and m.k[4] > 0]
        report = {"mode": self.args.mode, "interrupted": interrupted,
                  "elapsed_sec": monotonic() - self.started, "topics": self.topics, "recorded": self.records,
                  "input_candidates": select_inputs(self.topics), "calibrated_info_candidates": calibration,
                  "parameters_unanswered": sorted(self.pending_parameters), "errors": self.errors,
                  "parameter_services_unavailable": sorted(set(self.list_clients) - self.parameter_nodes),
                  "sport_pose_delta_velocity": self.sport.velocity,
                  "physical_measurements": notes,
                  "bag_messages": sum(r["bag_written"] for r in self.records.values()),
                  "status": "NO_DATA" if not sum(self.counts.values()) else "PARTIAL" if self.errors else "COLLECTED"}
        report["coverage"] = {name: bool(self.counts[kind]) for name, kind in {
            "image": "sensor_msgs/msg/Image", "cloud": "sensor_msgs/msg/PointCloud2",
            "camera_info": "sensor_msgs/msg/CameraInfo", "tf": "tf2_msgs/msg/TFMessage",
            "sport_state": "unitree_go/msg/SportModeState", "odom": "nav_msgs/msg/Odometry",
            "nav2_status": "action_msgs/msg/GoalStatusArray",
        }.items()}
        report["unresolved"] = [n for n in ("image", "cloud", "camera_info", "tf") if not report["coverage"][n]]
        if not calibration:
            report["unresolved"].append("camera_calibration")
        if report["status"] == "COLLECTED" and report["unresolved"]:
            report["status"] = "PARTIAL"
        write_json(self.output / "report.json", finite_json(report))
        summary = ("# 実機収集結果\n\n"
                   f"- 状態: {report['status']}\n- bagメッセージ数: {report['bag_messages']}\n"
                   f"- 校正情報候補: {calibration}\n- エラー数: {len(self.errors)}\n\n"
                   "このフォルダー全体または隣のtar.gzを渡してください。値の読み取りは不要です。\n"
                   "COLLECTEDは収集成功を示し、校正・TF・距離精度の正しさを保証しません。\n"
                   "未測定の距離・センサー位置はfield_notes.yamlでnullのまま残ります。\n")
        (self.output / "SUMMARY.md").write_text(summary, encoding="utf-8")
        return report


def configured_interface():
    """授業setup.shのCycloneDDS設定から明示されたNICだけを読む。推測でNICを選ばない。"""
    from xml.etree import ElementTree as ET
    value = os.environ.get("CYCLONEDDS_URI", "")
    try:
        if not value.lstrip().startswith("<"):
            value = Path(value.removeprefix("file://")).read_text(encoding="utf-8")
        root = ET.fromstring(value)
        interfaces = [e.get("name") for e in root.iter() if e.tag.split("}")[-1] == "NetworkInterface"]
        return interfaces[0] if len(interfaces) == 1 and interfaces[0] != "lo" else ""
    except (OSError, ValueError, ET.ParseError):
        return ""


def snapshot_sources(root, output):
    """今回使ったコードと教材の識別情報を残す。教材コードは実行しない。"""
    checksums = {}
    source = root / "navigation"
    for path in source.rglob("*"):
        rel = path.relative_to(source)
        if (not path.is_file() or set(rel.parts) & {".venv", "build", "install", "log", "bags", "__pycache__"}
                or path.suffix not in {".py", ".yaml", ".xml", ".cfg", ".md", ".sh", ".txt"}):
            continue
        data = path.read_bytes()
        target = output / "program_snapshot" / "navigation" / rel
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes(data)
        checksums[str(path.relative_to(root))] = hashlib.sha256(data).hexdigest()
    for path in (root / "ros2_go2").glob("*"):
        if path.is_file():
            checksums[str(path.relative_to(root))] = hashlib.sha256(path.read_bytes()).hexdigest()
    write_json(output / "source_checksums.json", checksums)


def main(argv=None):
    parser = argparse.ArgumentParser(description="実機の入力・設定・bagを自動収集します。移動指令は送信しません。")
    parser.add_argument("--mode", choices=["survey", "distance", "calibration", "motion"], default="survey")
    parser.add_argument("--duration", type=float, default=60)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--repo-root", type=Path, default=Path.cwd())
    parser.add_argument("--truth-distance", type=float)
    parser.add_argument("--label", default="chair")
    parser.add_argument("--bearing", type=float, default=0)
    parser.add_argument("--base-height", type=float)
    parser.add_argument("--base-frame", default="base_link")
    parser.add_argument("--board", default="8x6")
    parser.add_argument("--square", type=float, default=0.025)
    parser.add_argument("--measurements", type=Path)
    parser.add_argument("--notes", default="")
    # 既定値は自分のUSB-LANアダプタ（Realtek RTL8153、MAC 00:e0:4c:68:03:d9）。
    # 2026-11-18のアダプタ（enx9c69d36cc027）とは別の機器。
    parser.add_argument("--camera-interface", default="enx00e04c6803d9")
    parser.add_argument("--no-camera-sdk", action="store_true")
    parser.add_argument("--extra-file", type=Path, action="append", default=[])
    args = parser.parse_args(argv)
    if args.duration <= 0 or (args.mode == "distance" and (args.truth_distance is None or args.truth_distance <= 0)):
        parser.error("durationは正、distanceモードでは正の--truth-distanceが必要です。")
    args.measurements_data = {}
    if args.measurements:
        args.measurements_data = yaml.safe_load(args.measurements.read_text(encoding="utf-8"))
        if not isinstance(args.measurements_data, dict):
            parser.error("measurementsはYAMLの辞書にしてください。")
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ")
    output = args.output or args.repo_root / "navigation" / "bags" / (args.mode + "_" + stamp)
    output.mkdir(parents=True, exist_ok=False)
    write_json(output / "environment.json", {"python": sys.version, "argv": sys.argv,
               "environment": {k: os.environ.get(k) for k in ["ROS_DISTRO", "ROS_DOMAIN_ID", "RMW_IMPLEMENTATION", "CYCLONEDDS_URI", "ROS_LOCALHOST_ONLY"]}})
    versions = {}
    for package in ("numpy", "ultralytics", "cyclonedds", "unitree_sdk2_python"):
        try:
            versions[package] = importlib.metadata.version(package)
        except importlib.metadata.PackageNotFoundError:
            versions[package] = None
    write_json(output / "software_versions.json", versions)
    for name, command in [("addresses", ["ip", "-j", "addr"]), ("routes", ["ip", "-j", "route"]),
                          ("kernel", ["uname", "-a"]), ("git", ["git", "-C", str(args.repo_root), "rev-parse", "HEAD"])]:
        capture_command(output, name, command)
    snapshot_sources(args.repo_root, output)
    rclpy.init()
    node = None
    interrupted = False
    failed = False
    try:
        node = SessionCollector(args, output)
        print(f"収集中（{args.duration:g}秒）：{output}", flush=True)
        while rclpy.ok() and monotonic() - node.started < args.duration:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        interrupted = True
    except Exception as error:
        failed = True
        write_json(output / "collection_error.json", {"error": str(error)})
    finally:
        if node:
            try:
                node.finish(interrupted)
            except Exception as error:
                failed = True
                write_json(output / "finalization_error.json", {"error": str(error)})
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    for index, path in enumerate(args.extra_file):
        target = output / "run_logs" / (str(index) + "_" + path.name)
        target.parent.mkdir(parents=True, exist_ok=True)
        if path.is_file():
            shutil.copyfile(path, target)
        else:
            write_json(target.with_suffix(".missing.json"), {"missing_file": str(path)})
    archive = output.with_name(output.name + ".tar.gz")
    with tarfile.open(archive, "w:gz", compresslevel=1) as stream:
        stream.add(output, arcname=output.name)
    print(f"収集終了。このファイルを渡してください：{archive}", flush=True)
    if failed or not node or not sum(node.counts.values()):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
