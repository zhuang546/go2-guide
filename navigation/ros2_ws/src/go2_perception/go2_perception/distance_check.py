"""連続検出と巻尺の実測値を比較し、距離誤差をJSONへ保存する。bag再生でも利用可能。"""

import json
from pathlib import Path
from time import monotonic

import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import String


def summarize(samples, truth, frames, rejected, minimum=20, tolerance=0.2):
    """誤差=推定値-実測値。検出なしと精度不合格を区別する。"""
    values = np.asarray(samples, dtype=float)
    result = {"truth_distance_m": truth, "frames": frames, "samples": len(values),
              "rejected_ambiguous_frames": rejected, "minimum_samples": minimum,
              "tolerance_m": tolerance, "status": "INSUFFICIENT_DATA"}
    if not len(values):
        return result
    errors = values - truth
    result.update(mean_distance_m=float(values.mean()), bias_m=float(errors.mean()),
                  mae_m=float(np.abs(errors).mean()), rmse_m=float(np.sqrt(np.mean(errors ** 2))),
                  p95_absolute_error_m=float(np.percentile(np.abs(errors), 95)),
                  stddev_m=float(values.std()), detection_ratio=len(values) / max(frames, 1))
    if len(values) >= minimum:
        result["status"] = "PASS" if result["p95_absolute_error_m"] <= tolerance else "FAIL"
    return result


class DistanceCheck(Node):
    def __init__(self):
        super().__init__("distance_check")
        self._truth = self.declare_parameter("truth_distance", 0.0).value
        self._label = self.declare_parameter("label", "chair").value
        self._duration = self.declare_parameter("duration", 15.0).value
        self._minimum = self.declare_parameter("minimum_samples", 20).value
        self._tolerance = self.declare_parameter("tolerance", 0.2).value
        self._output = self.declare_parameter("output", "/tmp/go2_distance_check.json").value
        if self._truth <= 0 or self._duration <= 0 or self._minimum < 1 or self._tolerance <= 0:
            raise ValueError("truth_distance、duration、minimum_samples、toleranceは正の値が必要です。")
        self.samples, self.rows, self.frames, self.rejected = [], [], 0, 0
        self._seen = set()
        self._start = monotonic()
        self.done = False
        self.result = None
        self.create_subscription(String, "measurements", self._on_measurement, 10)
        self.create_timer(0.1, self._tick)

    def _on_measurement(self, message):
        if self.done:
            return
        data = json.loads(message.data)
        stamp = data["stamp_sec"]
        if stamp in self._seen:
            return
        self._seen.add(stamp)
        self.frames += 1
        candidates = [o for o in data["objects"] if o["label"] == self._label]
        if len(candidates) != 1:
            if len(candidates) > 1:
                self.rejected += 1
            return
        distance = float(candidates[0]["distance_m"])
        if not np.isfinite(distance) or distance <= 0:
            return
        self.samples.append(distance)
        self.rows.append({"stamp_sec": stamp, "distance_m": distance,
                          "bearing_deg": candidates[0]["bearing_deg"],
                          "sync_delta_sec": data["sync_delta_sec"]})

    def _tick(self):
        if monotonic() - self._start >= self._duration:
            self.finish()

    def finish(self):
        if self.done:
            return
        self.result = summarize(self.samples, self._truth, self.frames, self.rejected,
                                self._minimum, self._tolerance)
        self.result.update(label=self._label, measurements=self.rows,
                           truth_source="manual_tape_measure_base_origin_to_nearest_surface")
        path = Path(self._output)
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(self.result, ensure_ascii=False, indent=2), encoding="utf-8")
        self.get_logger().info(json.dumps({k: v for k, v in self.result.items() if k != "measurements"}))
        self.done = True


def main(args=None):
    rclpy.init(args=args)
    node = DistanceCheck()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        node.finish()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if node.result["status"] != "PASS":
        raise SystemExit(1)
