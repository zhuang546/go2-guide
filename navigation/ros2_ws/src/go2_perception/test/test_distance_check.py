import pytest

from go2_perception.distance_check import summarize


def test_distance_metrics_and_pass_fail():
    result = summarize([0.9, 1.1], 1.0, 4, 1, minimum=2)
    assert result["status"] == "PASS"
    assert result["mae_m"] == pytest.approx(0.1)
    assert result["bias_m"] == pytest.approx(0)
    assert result["rmse_m"] == pytest.approx(0.1)
    assert result["detection_ratio"] == 0.5
    assert summarize([1.5] * 20, 1, 20, 0)["status"] == "FAIL"


def test_no_detections_is_not_zero_error():
    result = summarize([], 1, 0, 0)
    assert result["status"] == "INSUFFICIENT_DATA"
    assert "mae_m" not in result
    assert summarize([1.0], 1, 10, 0)["status"] == "INSUFFICIENT_DATA"
