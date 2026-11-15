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
