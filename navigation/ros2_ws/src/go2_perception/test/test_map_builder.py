"""map_builder.pyの単体テスト。ROSなしで実行できる。"""

from pathlib import Path
import tempfile
import unittest

import numpy as np

from go2_perception.map_builder import (
    FREE, OCCUPIED, UNKNOWN, build_grid, main, read_pcd, write_map,
)

# 格子0.1m。床の点で(0,0)(1,0)(2,0)(2,1)が自由、(1,0)は障害物2点で占有、
# (2,0)の障害物1点は雑音として無視、(0,1)(1,1)は点がないので不明。
POINTS = np.array([
    [0.00, 0.00, 0.0], [0.15, 0.05, 0.0], [0.25, 0.05, 0.0], [0.25, 0.15, 0.0],
    [0.15, 0.05, 0.5], [0.15, 0.06, 0.5], [0.25, 0.05, 0.5],
    [0.05, 0.15, 2.0],  # 天井側の点は使わない
])
EXPECTED = np.array([[FREE, OCCUPIED, FREE], [UNKNOWN, UNKNOWN, FREE]], dtype=np.uint8)


def pcd_header(fields, sizes, types, count, data):
    return (f"# .PCD v0.7\nVERSION 0.7\nFIELDS {' '.join(fields)}\n"
            f"SIZE {' '.join(sizes)}\nTYPE {' '.join(types)}\n"
            f"COUNT {' '.join(['1'] * len(fields))}\nWIDTH {count}\nHEIGHT 1\n"
            f"VIEWPOINT 0 0 0 1 0 0 0\nPOINTS {count}\nDATA {data}\n").encode("ascii")


class MapBuilderTest(unittest.TestCase):
    def setUp(self):
        self._dir = tempfile.TemporaryDirectory()
        self.dir = Path(self._dir.name)

    def tearDown(self):
        self._dir.cleanup()

    def test_read_ascii_pcd(self):
        path = self.dir / "a.pcd"
        path.write_bytes(pcd_header(["intensity", "x", "y", "z"], ["4"] * 4,
                                    ["F"] * 4, 2, "ascii")
                         + b"9 1 2 3\n9 4 5 nan\n")
        np.testing.assert_allclose(read_pcd(path), [[1.0, 2.0, 3.0]])

    def test_read_binary_pcd(self):
        path = self.dir / "b.pcd"
        record = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("rgb", "<u4")])
        data = np.array([(1, 2, 3, 7), (4, 5, 6, 7)], dtype=record)
        path.write_bytes(pcd_header(["x", "y", "z", "rgb"], ["4"] * 4,
                                    ["F", "F", "F", "U"], 2, "binary") + data.tobytes())
        np.testing.assert_allclose(read_pcd(path), [[1, 2, 3], [4, 5, 6]])

    def test_compressed_pcd_is_rejected(self):
        path = self.dir / "c.pcd"
        path.write_bytes(pcd_header(["x", "y", "z"], ["4"] * 3, ["F"] * 3, 0,
                                    "binary_compressed"))
        with self.assertRaises(ValueError):
            read_pcd(path)

    def test_build_grid(self):
        grid, origin = build_grid(POINTS, 0.1, 0.0, 0.05, 0.10, 1.0, 2)
        np.testing.assert_array_equal(grid, EXPECTED)
        np.testing.assert_allclose(origin, [0.0, 0.0])

    def test_write_map_flips_rows_for_map_server(self):
        yaml_path = write_map(EXPECTED, (1.0, -2.0), 0.1, self.dir / "maps" / "room")
        image = (self.dir / "maps" / "room.pgm").read_bytes()
        header = b"P5\n3 2\n255\n"
        self.assertTrue(image.startswith(header))
        # 画像の先頭行は地図の最大y側（格子の行1）。
        self.assertEqual(list(image[len(header):]), [UNKNOWN, UNKNOWN, FREE,
                                                      FREE, OCCUPIED, FREE])
        text = yaml_path.read_text(encoding="utf-8")
        self.assertIn("image: room.pgm\n", text)
        self.assertIn("origin: [1.000, -2.000, 0.0]\n", text)
        self.assertIn("free_thresh: 0.1\n", text)
        # map_serverの判定式occ = 1 - 画素/255で、不明の画素が閾値の間に入ること。
        self.assertTrue(0.1 < 1.0 - UNKNOWN / 255.0 < 0.65)

    def test_command_line(self):
        path = self.dir / "room.pcd"
        record = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4")])
        path.write_bytes(pcd_header(["x", "y", "z"], ["4"] * 3, ["F"] * 3,
                                    len(POINTS), "binary")
                         + POINTS.astype(np.float32).view(record).tobytes())
        main([str(path), str(self.dir / "room"), "--floor-z", "0.0",
              "--resolution", "0.1"])
        self.assertTrue((self.dir / "room.yaml").exists())
        with self.assertRaises(SystemExit):
            main([str(path), str(self.dir / "bad"), "--floor-z", "0.0",
                  "--min-height", "0.01"])


if __name__ == "__main__":
    unittest.main()
