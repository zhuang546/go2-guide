"""実機を有線LANで接続したときに一度だけ実行し、Go2前方カメラの取得方法を自動で検査する。

検査する経路（どれかが失敗しても次へ進む）：
1. GStreamerのUDPマルチキャスト（既定230.1.1.1:1720、H.264/RTP）：パケット受信とデコード
2. ROS Topic：sensor_msgs/Image・CompressedImage・unitree_go/Go2FrontVideoData（/frontvideostream）
3. unitree_sdk2pyのVideoClient（ROSなし/ROSあり）
4. WebRTCの映像トラック（--webrtcを付けた場合だけ。interactionの.envが必要）
あわせて、環境・ライブラリ、Go2とPCの時刻差、内蔵障害物回避の状態（読み取りのみ）、
このPCでのYOLO推論速度を記録する。移動指令や設定変更の要求は送らない。

結果はnavigation/bags/camera_probe_<UTC>/のreport.json・SUMMARY.md・画像と、同名の.tar.gzに保存する。
"""

import argparse
from datetime import datetime, timezone
import importlib.metadata
import json
import os
from pathlib import Path
import platform
import socket
import struct
import subprocess
import sys
import tarfile
import time

PACKAGES = ["numpy", "opencv-python", "opencv-contrib-python", "ultralytics", "torch", "av",
            "unitree_sdk2py", "cyclonedds", "unitree_webrtc_connect", "aiortc", "PyGObject"]
GST_ELEMENTS = ["udpsrc", "rtph264depay", "h264parse", "avdec_h264", "videoconvert", "jpegenc",
                "multifilesink", "appsink"]
SDK_SNIPPET = """
import sys
{prefix}
from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py.go2.video.video_client import VideoClient
ChannelFactoryInitialize(0, sys.argv[1])
client = VideoClient(); client.SetTimeout(3.0); client.Init()
code, data = client.GetImageSample()
print("CODE", code, "BYTES", len(data))
if code == 0:
    open(sys.argv[2], "wb").write(bytes(data))
"""
WEBRTC_SNIPPET = """
import asyncio, sys
import cv2
from interaction.go2_voice.config import load_settings
from interaction.go2_voice.connection import open_robot

async def main(path):
    async with open_robot(load_settings()) as robot:
        got = asyncio.get_running_loop().create_future()
        async def on_track(track):
            frame = await track.recv()
            if not got.done():
                got.set_result(frame)
        robot.video.add_track_callback(on_track)
        robot.video.switchVideoChannel(True)
        frame = await asyncio.wait_for(got, 15)
        image = frame.to_ndarray(format="bgr24")
        cv2.imwrite(path, image)
        print("FRAME", image.shape)

asyncio.run(main(sys.argv[1]))
"""


def run(command, timeout=10, **kwargs):
    """コマンドを実行し、失敗やtimeoutも結果として返す（出力は末尾だけ）。"""
    try:
        r = subprocess.run(command, capture_output=True, text=True, timeout=timeout, **kwargs)
        return {"command": command, "returncode": r.returncode,
                "stdout": r.stdout[-3000:], "stderr": r.stderr[-3000:]}
    except (OSError, subprocess.TimeoutExpired) as error:
        return {"command": command, "error": f"{type(error).__name__}: {error}"}


def stage(report, name, function, *args):
    started = time.monotonic()
    try:
        report[name] = function(*args)
    except Exception as error:  # 1つの検査の失敗で全体を止めない
        report[name] = {"error": f"{type(error).__name__}: {error}"}
    report[name]["elapsed_sec"] = round(time.monotonic() - started, 2)
    print(f"[{name}] {report[name].get('verdict', report[name].get('error', 'done'))}", flush=True)


def nic_ipv4(nic):
    output = run(["ip", "-4", "-o", "addr", "show", "dev", nic]).get("stdout", "")
    for token in output.split():
        if "/" in token and token.count(".") == 3:
            return token.split("/")[0]
    return None


def check_environment(nic, go2_ip):
    versions = {}
    for name in PACKAGES:
        try:
            versions[name] = importlib.metadata.version(name)
        except importlib.metadata.PackageNotFoundError:
            versions[name] = None
    opencv = {}
    for label, python in (("this_python", sys.executable), ("system_python", "/usr/bin/python3")):
        r = run([python, "-c", "import cv2,re;i=cv2.getBuildInformation();"
                 "m=re.search(r'GStreamer:\\s*(\\S+)',i);print(cv2.__version__, m.group(1) if m else '?')"])
        opencv[label] = r.get("stdout", "").strip() or r.get("stderr", r.get("error", ""))[-300:]
    gi = run([sys.executable, "-c", "import gi;gi.require_version('Gst','1.0');"
              "from gi.repository import Gst;Gst.init(None);print(Gst.version_string())"])
    return {
        "verdict": "recorded",
        "python": sys.version, "executable": sys.executable, "machine": platform.machine(),
        "platform": platform.platform(), "nic": nic, "nic_ipv4": nic_ipv4(nic),
        "env": {k: os.environ.get(k) for k in ("ROS_DISTRO", "RMW_IMPLEMENTATION", "ROS_DOMAIN_ID",
                                                "ROS_LOCALHOST_ONLY", "CYCLONEDDS_URI", "CYCLONEDDS_HOME")},
        "packages": versions, "opencv_version_and_gstreamer": opencv,
        "pygobject_gstreamer": gi.get("stdout", "").strip() or gi.get("stderr", gi.get("error", ""))[-300:],
        "gst_elements": {e: run(["gst-inspect-1.0", e]).get("returncode") == 0 for e in GST_ELEMENTS},
        "ping_go2": run(["ping", "-c", "2", "-W", "2", go2_ip]).get("returncode") == 0,
        "ip_addr": run(["ip", "-br", "addr"]).get("stdout"),
    }


def analyze_bytes(data):
    """先頭のバイト列からJPEG/H.264(Annex B)を推定し、H.264ならNAL種別を数える。"""
    data = bytes(data)
    result = {"length": len(data), "head_hex": data[:24].hex()}
    if data[:2] == b"\xff\xd8":
        result["format"] = "jpeg"
        return result
    nal_types, i = {}, 0
    while len(nal_types) < 50:
        i = data.find(b"\x00\x00\x01", i)
        if i < 0 or i + 3 >= len(data):
            break
        kind = data[i + 3] & 0x1F
        nal_types[kind] = nal_types.get(kind, 0) + 1
        i += 3
    if nal_types:
        result["format"] = "h264_annexb"
        result["nal_type_counts"] = {str(k): v for k, v in sorted(nal_types.items())}
    else:
        result["format"] = "unknown"
    return result


def decode_h264(data, path):
    """PyAVでH.264のバイト列をデコードし、最初のフレームを保存する。"""
    import av
    import cv2
    codec = av.CodecContext.create("h264", "r")
    frames = 0
    for packet in codec.parse(bytes(data)):
        for frame in codec.decode(packet):
            if frames == 0:
                image = frame.to_ndarray(format="bgr24")
                cv2.imwrite(str(path), image)
                size = [frame.width, frame.height]
            frames += 1
    return {"frames": frames, "size": size if frames else None, "saved": str(path) if frames else None}


def probe_multicast(out, group, port, nic, seconds):
    """マルチキャストに参加してUDPを受信し、RTPヘッダーとH.264のNAL種別を調べる。"""
    nic_ip = nic_ipv4(nic)
    if not nic_ip:
        return {"verdict": "FAIL", "reason": f"{nic}にIPv4がありません"}
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("", port))
    sock.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP,
                    struct.pack("4s4s", socket.inet_aton(group), socket.inet_aton(nic_ip)))
    sock.settimeout(0.5)
    packets, total, samples, senders = 0, 0, [], set()
    deadline = time.monotonic() + seconds
    try:
        while time.monotonic() < deadline:
            try:
                data, sender = sock.recvfrom(65535)
            except socket.timeout:
                continue
            packets, total = packets + 1, total + len(data)
            senders.add(sender[0])
            if len(samples) < 8 and len(data) >= 13:
                samples.append({"length": len(data), "rtp_version": data[0] >> 6,
                                "payload_type": data[1] & 0x7F,
                                "h264_nal_type_if_rtp": data[12] & 0x1F, "head_hex": data[:16].hex()})
    finally:
        sock.close()
    return {"verdict": "OK" if packets else "FAIL", "group": group, "port": port, "nic_ip": nic_ip,
            "packets": packets, "bytes": total, "packets_per_sec": round(packets / seconds, 1),
            "senders": sorted(senders), "samples": samples}


def probe_gstreamer(out, group, port, nic, seconds):
    """gst-launchでデコードしてJPEGを保存できるか。成功したpipelineをgst_cameraへそのまま使える。"""
    folder = out / "gstreamer"
    folder.mkdir(exist_ok=True)
    source = (f"udpsrc address={group} port={port} multicast-iface={nic} "
              "! application/x-rtp, media=video, encoding-name=H264 "
              "! rtph264depay ! h264parse ! avdec_h264 ! videoconvert")
    command = ["gst-launch-1.0", "-e", *f"{source} ! jpegenc ! multifilesink location={folder}/frame_%04d.jpg "
               "max-files=5".split()]
    result = run(command, timeout=seconds)
    files = sorted(folder.glob("frame_*.jpg"))
    size = None
    if files:
        try:
            import cv2
            image = cv2.imread(str(files[-1]))
            size = [image.shape[1], image.shape[0]] if image is not None else None
        except ImportError:
            pass
    # timeoutで止めるのが正常（ストリームは終わらない）。保存できたかで判定する。
    return {"verdict": "OK" if files else "FAIL", "frames_saved": [str(f) for f in files],
            "frame_size": size, "pipeline_for_gst_camera":
            source.replace(f"multicast-iface={nic}", "multicast-iface={interface}")
            + " ! video/x-raw,format=BGR ! appsink name=sink max-buffers=1 drop=true sync=false",
            "gst_launch": {k: v for k, v in result.items() if k != "stdout"}}


def probe_ros(out, seconds):
    """ROSのカメラ候補Topic、Go2とPCの時刻差、内蔵障害物回避の状態（SwitchGetのみ）を調べる。"""
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rosidl_runtime_py.utilities import get_message
    from go2_perception.detection import image_to_bgr
    rclpy.init()
    node = rclpy.create_node("go2_camera_probe")
    try:
        until = time.monotonic() + 3.0
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=0.1)
        topics = dict(node.get_topic_names_and_types())
        wanted = {"sensor_msgs/msg/Image", "sensor_msgs/msg/CompressedImage", "unitree_go/msg/Go2FrontVideoData"}
        candidates = {t: k[0] for t, k in topics.items() if len(k) == 1 and k[0] in wanted}
        received = {t: [] for t in candidates}
        offsets, avoid = [], {}
        subscriptions = []
        for topic, kind in candidates.items():
            try:
                subscriptions.append(node.create_subscription(
                    get_message(kind), topic, lambda m, t=topic: received[t].append((time.monotonic(), m))
                    if len(received[t]) < 400 else None, qos_profile_sensor_data))
            except Exception as error:
                received[topic] = f"subscribe failed: {error}"
        if "/utlidar/cloud" in topics:
            from sensor_msgs.msg import PointCloud2

            def on_cloud(message):
                if len(offsets) < 50:
                    stamp = message.header.stamp.sec + message.header.stamp.nanosec / 1e9
                    offsets.append(stamp - node.get_clock().now().nanoseconds / 1e9)
            subscriptions.append(node.create_subscription(PointCloud2, "/utlidar/cloud", on_cloud,
                                                          qos_profile_sensor_data))
        try:
            from unitree_api.msg import Request, Response
            publisher = node.create_publisher(Request, "/api/obstacles_avoid/request", 10)
            subscriptions.append(node.create_subscription(
                Response, "/api/obstacles_avoid/response",
                lambda m: avoid.update(api_id=m.header.identity.api_id, code=m.header.status.code,
                                       data=m.data), 10))
            request = Request()
            request.header.identity.id = time.time_ns() % (1 << 62)
            request.header.identity.api_id = 1002  # SwitchGet（読み取りのみ）
            request.parameter = "{}"
        except ImportError as error:
            publisher, avoid["error"] = None, str(error)
        start = last_request = time.monotonic() - 1.0
        while time.monotonic() - start < seconds + 1.0:
            if publisher is not None and not avoid and time.monotonic() - last_request >= 1.0:
                last_request = time.monotonic()
                publisher.publish(request)
            rclpy.spin_once(node, timeout_sec=0.05)
        results = {}
        folder = out / "ros"
        folder.mkdir(exist_ok=True)
        for topic, items in received.items():
            if isinstance(items, str):
                results[topic] = {"type": candidates[topic], "error": items}
                continue
            entry = {"type": candidates[topic], "messages": len(items),
                     "hz": round(len(items) / seconds, 2)}
            if items:
                first = items[0][1]
                name = topic.strip("/").replace("/", "_")
                if candidates[topic] == "sensor_msgs/msg/Image":
                    entry.update(width=first.width, height=first.height, encoding=first.encoding,
                                 frame_id=first.header.frame_id)
                    image = image_to_bgr(first.encoding, first.height, first.width, first.step, first.data)
                    if image is not None:
                        import cv2
                        cv2.imwrite(str(folder / f"{name}.png"), image)
                        entry["saved"] = str(folder / f"{name}.png")
                elif candidates[topic] == "sensor_msgs/msg/CompressedImage":
                    entry.update(format=first.format, frame_id=first.header.frame_id)
                    (folder / f"{name}.bin").write_bytes(bytes(first.data))
                else:  # Go2FrontVideoData
                    for field in ("video720p", "video360p", "video180p"):
                        chunks = [bytes(getattr(m, field)) for _, m in items if len(getattr(m, field))]
                        info = {"non_empty_messages": len(chunks)}
                        if chunks:
                            info["first"] = analyze_bytes(chunks[0])
                            stream = b"".join(chunks)[:30_000_000]
                            (folder / f"{name}_{field}.bin").write_bytes(stream)
                            if info["first"]["format"] == "h264_annexb":
                                try:
                                    info["decode"] = decode_h264(stream, folder / f"{name}_{field}.png")
                                except Exception as error:
                                    info["decode"] = {"error": f"{type(error).__name__}: {error}"}
                        entry[field] = info
                    entry["time_frame_first"] = int(first.time_frame)
            results[topic] = entry
        usable = [t for t, e in results.items() if e.get("saved") or any(
            (e.get(f) or {}).get("decode", {}).get("frames") for f in ("video720p", "video360p", "video180p"))]
        return {"verdict": "OK" if usable else "FAIL", "usable_topics": usable,
                "camera_topics": results, "all_topics": {t: k for t, k in sorted(topics.items())},
                "go2_header_minus_pc_sec": {
                    "samples": len(offsets),
                    "min": round(min(offsets), 3) if offsets else None,
                    "max": round(max(offsets), 3) if offsets else None},
                "builtin_obstacles_avoid_switch_get": avoid or {"error": "no response"}}
    finally:
        node.destroy_node()
        rclpy.shutdown()


def probe_sdk(out, nic):
    """VideoClientをROSなし(A)とROSノード作成後(B)で試す。camera_bridgeはBの条件で動く。"""
    results = {}
    for label, prefix in (("A_without_ros", ""), ("B_after_rclpy",
                          "import rclpy; rclpy.init(); _n = rclpy.create_node('sdk_probe')")):
        path = out / f"sdk_{label}.jpg"
        r = run([sys.executable, "-c", SDK_SNIPPET.format(prefix=prefix), nic, str(path)], timeout=25)
        results[label] = {"ok": path.exists(), "saved": str(path) if path.exists() else None, **r}
    ok = results["A_without_ros"]["ok"]
    return {"verdict": "OK" if ok else "FAIL", "same_process_as_ros_ok": results["B_after_rclpy"]["ok"], **results}


def probe_webrtc(out, repo_root):
    path = out / "webrtc_frame.png"
    r = run([sys.executable, "-c", WEBRTC_SNIPPET, str(path)], timeout=45, cwd=str(repo_root))
    return {"verdict": "OK" if path.exists() else "FAIL", "saved": str(path) if path.exists() else None, **r}


def probe_yolo(out):
    """このPC（VM）でのYOLO推論速度。max_rateとimage_sizeの決定に使う。"""
    import numpy as np
    from ultralytics import YOLO
    images = sorted(out.rglob("*.png")) + sorted(out.rglob("*.jpg"))
    frame = None
    if images:
        import cv2
        frame = cv2.imread(str(images[0]))
    if frame is None:
        frame = np.zeros((720, 1280, 3), dtype=np.uint8)
    model = YOLO("yolo11n-seg.pt")
    result = {"verdict": "recorded", "input_size": [frame.shape[1], frame.shape[0]]}
    for size in (640, 480, 320):
        model(frame, imgsz=size, verbose=False)  # 初回の準備時間を除く
        start = time.monotonic()
        for _ in range(10):
            detected = model(frame, imgsz=size, verbose=False)[0]
        result[f"imgsz_{size}_fps"] = round(10 / (time.monotonic() - start), 2)
    result["labels_on_sample"] = [detected.names[int(c)] for c in detected.boxes.cls.tolist()]
    return result


def recommend(report):
    gst, ros = report.get("gstreamer", {}), report.get("ros", {})
    sdk, nic = report.get("sdk2", {}), report.get("environment", {}).get("nic")
    if gst.get("verdict") == "OK":
        return f"camera:=gst network_interface:={nic}（gst_cameraの既定pipelineで動く見込み）"
    for topic in ros.get("usable_topics", []):
        if ros["camera_topics"][topic]["type"] == "sensor_msgs/msg/Image":
            return f"camera:=none image_topic:={topic}（既存のImage Topicを使う）"
    if ros.get("usable_topics"):
        return "Go2FrontVideoDataのデコーダーノードが必要（この結果を渡せば実装可能）"
    if sdk.get("verdict") == "OK":
        if sdk.get("same_process_as_ros_ok"):
            return f"camera:=sdk2 network_interface:={nic}"
        return "SDKはROSと別プロセスなら動く。別プロセス化したカメラ中継が必要（この結果を渡せば実装可能）"
    if report.get("webrtc", {}).get("verdict") == "OK":
        return "WebRTC映像のみ成功。音声と同じWebRTC接続を共有する中継が必要"
    return "どの経路でも映像を取得できませんでした。report.jsonの各errorを確認"


def write_summary(out, report):
    lines = ["# Go2カメラ検査結果", "", f"- 実行: {report['started_utc']}",
             f"- 推奨設定: **{report['recommendation']}**", "", "| 検査 | 結果 | 要点 |", "|---|---|---|"]
    env = report.get("environment", {})
    lines.append(f"| 環境 | {env.get('machine')} | NIC {env.get('nic')} {env.get('nic_ipv4')}, "
                 f"ping {env.get('ping_go2')}, OpenCV {env.get('opencv_version_and_gstreamer')} |")
    m = report.get("multicast", {})
    lines.append(f"| UDPマルチキャスト | {m.get('verdict', m.get('error'))} | "
                 f"{m.get('packets_per_sec')} pkt/s, senders {m.get('senders')} |")
    g = report.get("gstreamer", {})
    lines.append(f"| GStreamerデコード | {g.get('verdict', g.get('error'))} | size {g.get('frame_size')} |")
    r = report.get("ros", {})
    lines.append(f"| ROSカメラTopic | {r.get('verdict', r.get('error'))} | {r.get('usable_topics')} |")
    lines.append(f"| Go2 header − PC時刻 | - | {r.get('go2_header_minus_pc_sec')} |")
    lines.append(f"| 内蔵障害物回避(SwitchGet) | - | {r.get('builtin_obstacles_avoid_switch_get')} |")
    s = report.get("sdk2", {})
    lines.append(f"| SDK2 VideoClient | {s.get('verdict', s.get('error'))} | ROS同一プロセス {s.get('same_process_as_ros_ok')} |")
    w = report.get("webrtc", {})
    lines.append(f"| WebRTC映像 | {w.get('verdict', w.get('error', '未実行'))} | |")
    y = report.get("yolo", {})
    lines.append(f"| YOLO速度 | - | {{640: {y.get('imgsz_640_fps')}, 480: {y.get('imgsz_480_fps')}, "
                 f"320: {y.get('imgsz_320_fps')}}} fps {y.get('error', '')} |")
    lines += ["", "詳細はreport.json。このフォルダー（または.tar.gz）をそのまま渡してください。"]
    (out / "SUMMARY.md").write_text("\n".join(lines) + "\n", encoding="utf-8")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--nic", default="enx00e04c6803d9", help="Go2に接続したUbuntuのNIC名")
    parser.add_argument("--go2-ip", default="192.168.123.161")
    parser.add_argument("--multicast", default="230.1.1.1:1720", help="GROUP:PORT")
    parser.add_argument("--duration", type=float, default=8.0, help="各受信検査の秒数")
    parser.add_argument("--webrtc", action="store_true", help="WebRTC映像も試す（他のWebRTC接続は切っておく）")
    parser.add_argument("--skip-yolo", action="store_true")
    parser.add_argument("--repo-root", default=str(Path(__file__).resolve().parents[5]))
    args = parser.parse_args(argv)
    group, port = args.multicast.split(":")
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    out = Path(args.repo_root) / "navigation" / "bags" / f"camera_probe_{stamp}"
    out.mkdir(parents=True)
    report = {"started_utc": stamp, "args": vars(args), "robot_commands_sent": False}
    stage(report, "environment", check_environment, args.nic, args.go2_ip)
    stage(report, "multicast", probe_multicast, out, group, int(port), args.nic, args.duration)
    stage(report, "gstreamer", probe_gstreamer, out, group, int(port), args.nic, args.duration + 4)
    stage(report, "ros", probe_ros, out, args.duration)
    stage(report, "sdk2", probe_sdk, out, args.nic)
    if args.webrtc:
        stage(report, "webrtc", probe_webrtc, out, Path(args.repo_root))
    if not args.skip_yolo:
        stage(report, "yolo", probe_yolo, out)
    report["recommendation"] = recommend(report)
    (out / "report.json").write_text(json.dumps(report, ensure_ascii=False, indent=2, default=str),
                                     encoding="utf-8")
    write_summary(out, report)
    archive = out.with_suffix(".tar.gz")
    with tarfile.open(archive, "w:gz") as tar:
        tar.add(out, arcname=out.name)
    print(f"\n推奨設定: {report['recommendation']}\n結果: {out}\n渡すファイル: {archive}", flush=True)


if __name__ == "__main__":
    main()
