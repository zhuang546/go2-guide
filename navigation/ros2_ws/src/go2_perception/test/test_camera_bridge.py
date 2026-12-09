import numpy as np
import pytest
import yaml

from go2_perception.camera_bridge import load_calibration


def test_calibration_is_not_guessed(tmp_path):
    data = {"image_width": 640, "image_height": 480, "distortion_model": "plumb_bob",
            "camera_matrix": {"data": [500., 0., 320., 0., 500., 240., 0., 0., 1.]},
            "distortion_coefficients": {"data": [0.] * 5}}
    path = tmp_path / "camera.yaml"
    path.write_text(yaml.safe_dump(data))
    size, k, d = load_calibration(path)
    assert size == (640, 480)
    assert k[0, 0] == 500
    assert d.size == 5
    data["camera_matrix"]["data"][0] = 0
    path.write_text(yaml.safe_dump(data))
    with pytest.raises(ValueError):
        load_calibration(path)


def test_intrinsics_follow_the_downscaled_image():
    from go2_perception.camera_bridge import scale_intrinsics
    k = np.array([[900., 0., 640.], [0., 900., 360.], [0., 0., 1.]])
    scaled = scale_intrinsics((1280, 720), k, (640, 360))
    assert np.allclose(scaled, [[450., 0., 320.], [0., 450., 180.], [0., 0., 1.]])
    assert scale_intrinsics((1280, 720), k, (1280, 720)) is k
    assert scale_intrinsics((1280, 720), k, (640, 480)) is None   # 縦横比が違えば換算しない


def test_camera_pipeline_reduces_before_color_conversion():
    from go2_perception.gst_camera_node import DEFAULT_PIPELINE, build_pipeline, reduce_stage
    text = build_pipeline(DEFAULT_PIPELINE, "eth0", reduce_stage(10.0, 640, 360))
    assert "multicast-iface=eth0" in text
    assert text.index("videorate drop-only=true max-rate=10") < text.index("videoscale") < text.index("videoconvert")
    assert "video/x-raw,width=640,height=360" in text
    original = build_pipeline(DEFAULT_PIPELINE, "", reduce_stage(0, 0, 0))
    assert "videoscale" not in original and "videorate" not in original and "{" not in original
