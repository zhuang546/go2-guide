"""点群地図(PCD)を、Nav2 map_server用の2D占有格子地図(PGM+YAML)へ変換するオフラインツール。

前提：点群のz軸は鉛直上向き、単位はm。生成した地図の座標系は点群の座標系そのものになる。
床付近の点がある格子を自由、障害物の高さ帯の点が一定数以上ある格子を占有、
どちらもない格子を不明とする。点群だけでは「何もない空間」を観測できないため、
床が写っていない場所は不明のまま残る。
"""

import argparse
from pathlib import Path

import numpy as np

# map_serverのtrinary形式で使われる画素値（Nav2 map_ioの保存処理と同じ）。
FREE, UNKNOWN, OCCUPIED = 254, 205, 0
PCD_TYPES = {"F": "f", "I": "i", "U": "u"}


def read_pcd(path):
    """PCD(DATA ascii / binary)からx, y, zを(N, 3)のfloat配列で返す。非有限の点は捨てる。

    binary_compressedには対応しない。binaryはリトルエンディアンを前提とする。
    """
    with open(path, "rb") as stream:
        header = {}
        while "DATA" not in header:
            line = stream.readline()
            if not line:
                raise ValueError("PCDヘッダーにDATA行がありません。")
            words = line.decode("ascii").split()
            if words and not words[0].startswith("#"):
                header[words[0].upper()] = words[1:]
        body = stream.read()
    names = header["FIELDS"]
    if not {"x", "y", "z"} <= set(names):
        raise ValueError("PCDにx, y, zフィールドがありません。")
    counts = [int(c) for c in header.get("COUNT", ["1"] * len(names))]
    mode = header["DATA"][0].lower()
    if mode == "ascii":
        table = np.loadtxt(body.decode("ascii").splitlines(), ndmin=2)
        columns = np.cumsum([0] + counts[:-1])  # COUNT>1のフィールドは複数列を占める。
        xyz = table[:, [columns[names.index(axis)] for axis in "xyz"]]
    elif mode == "binary":
        dtype = np.dtype([
            (f"f{i}", f"<{PCD_TYPES[kind]}{size}", (count,))
            for i, (kind, size, count)
            in enumerate(zip(header["TYPE"], header["SIZE"], counts))
        ])
        data = np.frombuffer(body, dtype=dtype, count=int(header["POINTS"][0]))
        xyz = np.column_stack(
            [data[f"f{names.index(axis)}"][:, 0] for axis in "xyz"]
        ).astype(float)
    else:
        raise ValueError(f"未対応のDATA形式です：{mode}（ascii/binaryのみ対応）")
    return xyz[np.isfinite(xyz).all(axis=1)]


def build_grid(points, resolution, floor_z, floor_tolerance,
               min_height, max_height, min_points):
    """点群から格子(行=y, 列=x)と左下格子の原点(x, y)を返す。行0がyの最小側。

    min_pointsは占有とする格子内の最小点数で、まばらな雑音点を占有にしないためにある。
    """
    height = points[:, 2] - floor_z
    floor = np.abs(height) <= floor_tolerance
    obstacle = (height >= min_height) & (height <= max_height)
    used = floor | obstacle
    if not used.any():
        raise ValueError("床・障害物の高さ帯に点がありません。--floor-zを確認してください。")
    origin = points[used, :2].min(axis=0)
    cells = np.floor((points[:, :2] - origin) / resolution).astype(int)
    width, rows = cells[used].max(axis=0) + 1
    grid = np.full((rows, width), UNKNOWN, dtype=np.uint8)
    grid[cells[floor, 1], cells[floor, 0]] = FREE
    hits = np.zeros(grid.shape, dtype=int)
    np.add.at(hits, (cells[obstacle, 1], cells[obstacle, 0]), 1)
    grid[hits >= min_points] = OCCUPIED  # 床の点があっても障害物の点を優先する。
    return grid, origin


def write_map(grid, origin, resolution, prefix):
    """PGM(P5)とmap_server用YAMLを書き、YAMLのパスを返す。

    map_serverは画像の行0を地図の最大y側として読むため、上下反転して保存する。
    不明(205)はocc = 1 - 205/255 ≈ 0.196となり、free_threshを0.25にすると
    自由と判定される。free_threshを0.1にして不明として読ませる。
    """
    prefix = Path(prefix)
    prefix.parent.mkdir(parents=True, exist_ok=True)
    image_path = prefix.with_suffix(".pgm")
    rows, width = grid.shape
    image_path.write_bytes(
        f"P5\n{width} {rows}\n255\n".encode("ascii") + np.flipud(grid).tobytes()
    )
    yaml_path = prefix.with_suffix(".yaml")
    yaml_path.write_text(
        f"image: {image_path.name}\n"
        "mode: trinary\n"
        f"resolution: {resolution}\n"
        f"origin: [{origin[0]:.3f}, {origin[1]:.3f}, 0.0]\n"
        "negate: 0\n"
        "occupied_thresh: 0.65\n"
        "free_thresh: 0.1\n",
        encoding="utf-8",
    )
    return yaml_path


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="点群地図(PCD)をNav2 map_server用の2D地図(PGM+YAML)に変換する。"
    )
    parser.add_argument("pcd", help="入力PCDファイル")
    parser.add_argument("output", help="出力パスの接頭辞（例：maps/classroom）")
    parser.add_argument("--floor-z", type=float, required=True,
                        help="点群座標系での床のz[m]")
    parser.add_argument("--resolution", type=float, default=0.05, help="格子の一辺[m]")
    parser.add_argument("--floor-tolerance", type=float, default=0.05,
                        help="床とみなすzの幅（±m）")
    parser.add_argument("--min-height", type=float, default=0.10,
                        help="障害物とみなす床からの最小高さ[m]")
    parser.add_argument("--max-height", type=float, default=1.00,
                        help="障害物とみなす床からの最大高さ[m]")
    parser.add_argument("--min-points", type=int, default=2,
                        help="占有とする格子内の最小点数")
    args = parser.parse_args(argv)
    if (args.resolution <= 0.0 or args.min_points < 1
            or not args.floor_tolerance < args.min_height < args.max_height):
        parser.error("resolution>0、min-points>=1、"
                     "floor-tolerance < min-height < max-heightにしてください。")
    points = read_pcd(args.pcd)
    grid, origin = build_grid(points, args.resolution, args.floor_z,
                              args.floor_tolerance, args.min_height,
                              args.max_height, args.min_points)
    yaml_path = write_map(grid, origin, args.resolution, args.output)
    print(f"{len(points)}点から{grid.shape[1]}x{grid.shape[0]}格子の地図を作成しました：{yaml_path}")


if __name__ == "__main__":
    main()
