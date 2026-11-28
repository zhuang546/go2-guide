"""カメラ検査の判定（バイト列の形式・推奨設定）を確認する。実機・ROSは不要。"""

from go2_perception.camera_probe import analyze_bytes, recommend, write_summary


def test_detects_jpeg_and_h264_annexb():
    assert analyze_bytes(b"\xff\xd8\xff\xe0rest")["format"] == "jpeg"
    stream = b"\x00\x00\x00\x01\x67sps\x00\x00\x00\x01\x68pps\x00\x00\x01\x65idr"
    result = analyze_bytes(stream)
    assert result["format"] == "h264_annexb"
    assert result["nal_type_counts"] == {"5": 1, "7": 1, "8": 1}
    assert analyze_bytes(b"random")["format"] == "unknown"


def test_recommendation_prefers_gstreamer_then_ros_then_sdk():
    env = {"environment": {"nic": "enx0"}}
    assert "camera:=gst network_interface:=enx0" in recommend({**env, "gstreamer": {"verdict": "OK"}})
    ros = {"usable_topics": ["/cam"], "camera_topics": {"/cam": {"type": "sensor_msgs/msg/Image"}}}
    assert "image_topic:=/cam" in recommend({**env, "ros": ros})
    video = {"usable_topics": ["/frontvideostream"],
             "camera_topics": {"/frontvideostream": {"type": "unitree_go/msg/Go2FrontVideoData"}}}
    assert "Go2FrontVideoData" in recommend({**env, "ros": video})
    assert "camera:=sdk2" in recommend({**env, "sdk2": {"verdict": "OK", "same_process_as_ros_ok": True}})
    assert "別プロセス" in recommend({**env, "sdk2": {"verdict": "OK", "same_process_as_ros_ok": False}})
    assert "取得できません" in recommend(env)


def test_summary_is_written_even_when_stages_failed(tmp_path):
    report = {"started_utc": "x", "recommendation": "none", "ros": {"error": "ImportError"}}
    write_summary(tmp_path, report)
    assert "ImportError" in (tmp_path / "SUMMARY.md").read_text(encoding="utf-8")
