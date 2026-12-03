"""案内の画面表示（RVizのImageで見る横長のバナー）を描く。ROS非依存。

カーナビのように左に矢印、右に大きな見出しと補足を描く。日本語フォント（Noto Sans CJK等）が
見つからない環境では、文字化けを避けて英語の見出しで描く。
"""

from functools import lru_cache
from pathlib import Path
import shutil
import subprocess

import numpy as np

WIDTH, HEIGHT = 960, 200
COLORS = {"normal": (21, 72, 140), "warn": (196, 120, 0), "stop": (176, 32, 32), "done": (24, 128, 64)}
FONT_CANDIDATES = (
    "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc",
    "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
    "/usr/share/fonts/noto-cjk/NotoSansCJK-Regular.ttc",
    "/usr/share/fonts/truetype/fonts-japanese-gothic.ttf",
    "/usr/share/fonts/truetype/takao-gothic/TakaoPGothic.ttf",
    "/usr/share/fonts/opentype/ipafont-gothic/ipagp.ttf",
)
ENGLISH = {"straight": "Go straight", "left": "Turn left", "right": "Turn right",
           "arriving": "Arriving soon", "hold": "Paused (person ahead)", "arrived": "Arrived",
           "stopped": "Guidance stopped", "idle": "Waiting", "planning": "Planning route",
           "navigating": "Guiding"}


@lru_cache(maxsize=1)
def japanese_font_path():
    for candidate in FONT_CANDIDATES:
        if Path(candidate).is_file():
            return candidate
    if shutil.which("fc-match"):
        try:
            found = subprocess.run(["fc-match", "-f", "%{file}", ":lang=ja"], capture_output=True,
                                   text=True, timeout=3).stdout.strip()
        except (OSError, subprocess.SubprocessError):
            found = ""
        if found and Path(found).is_file() and any(k in found for k in ("CJK", "Gothic", "IPA", "Takao")):
            return found
    return None


@lru_cache(maxsize=8)
def _font(size):
    from PIL import ImageFont
    path = japanese_font_path()
    return ImageFont.truetype(path, size) if path else None


def _arrow(draw, icon, box, color=(255, 255, 255)):
    """box=(x0, y0, x1, y1)の中にアイコンを描く。"""
    x0, y0, x1, y1 = box
    cx, cy, w, h = (x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0
    shaft = w * 0.16
    if icon == "straight":
        draw.rectangle([cx - shaft / 2, cy - h * 0.1, cx + shaft / 2, y1 - h * 0.08], fill=color)
        draw.polygon([(cx, y0 + h * 0.06), (cx - w * 0.34, cy), (cx + w * 0.34, cy)], fill=color)
    elif icon in ("left", "right"):
        s = -1 if icon == "left" else 1
        # 下から上へ伸び、上で左右に曲がる矢印。
        draw.rectangle([cx - shaft / 2 - s * w * 0.12, cy - h * 0.12, cx + shaft / 2 - s * w * 0.12, y1 - h * 0.08],
                       fill=color)
        bar_x = sorted([cx - s * w * 0.12 - s * shaft / 2, cx + s * w * 0.16])
        draw.rectangle([bar_x[0], cy - h * 0.12 - shaft, bar_x[1], cy - h * 0.12], fill=color)
        tip = cx + s * w * 0.44
        base = cx + s * w * 0.14
        mid = cy - h * 0.12 - shaft / 2
        draw.polygon([(tip, mid), (base, mid - h * 0.26), (base, mid + h * 0.26)], fill=color)
    elif icon == "hold":
        r = min(w, h) * 0.42
        points = [(cx + r * np.cos(np.radians(22.5 + 45 * i)), cy + r * np.sin(np.radians(22.5 + 45 * i)))
                  for i in range(8)]
        draw.polygon(points, fill=color)
        draw.rectangle([cx - r * 0.6, cy - r * 0.16, cx + r * 0.6, cy + r * 0.16], fill=(176, 32, 32))
    elif icon in ("arriving", "arrived"):
        r = min(w, h) * 0.3
        draw.ellipse([cx - r, y0 + h * 0.08, cx + r, y0 + h * 0.08 + 2 * r], fill=color)
        draw.polygon([(cx - r * 0.85, y0 + h * 0.08 + r * 1.5), (cx + r * 0.85, y0 + h * 0.08 + r * 1.5),
                      (cx, y1 - h * 0.06)], fill=color)
        inner = r * 0.42
        draw.ellipse([cx - inner, y0 + h * 0.08 + r - inner, cx + inner, y0 + h * 0.08 + r + inner],
                     fill=COLORS["done"] if icon == "arrived" else COLORS["normal"])
    elif icon == "stopped":
        d = min(w, h) * 0.32
        draw.line([(cx - d, cy - d), (cx + d, cy + d)], fill=color, width=int(shaft))
        draw.line([(cx - d, cy + d), (cx + d, cy - d)], fill=color, width=int(shaft))
    else:  # idle / planning / navigating
        r = min(w, h) * 0.08
        for k in (-1, 0, 1):
            draw.ellipse([cx + k * 3 * r - r, cy - r, cx + k * 3 * r + r, cy + r], fill=color)


def render(view, width=WIDTH, height=HEIGHT):
    """announcer.view()の辞書からRGBの画像（numpy uint8, height×width×3）を作る。"""
    level = view.get("level", "normal")
    background = COLORS.get(level, COLORS["normal"])
    try:
        from PIL import Image, ImageDraw
    except ImportError:
        return _render_cv2(view, background, width, height)
    image = Image.new("RGB", (width, height), background)
    draw = ImageDraw.Draw(image)
    _arrow(draw, view.get("icon", "idle"), (20, 20, height - 20, height - 20))
    left = height + 10
    big, small = _font(64), _font(28)
    if big is not None:
        draw.text((left, 18), view.get("title", ""), font=big, fill=(255, 255, 255))
        if view.get("detail"):
            draw.text((left, 106), view["detail"], font=small, fill=(235, 235, 235))
        if view.get("last_text"):
            draw.text((left, 150), "「" + view["last_text"] + "」", font=small, fill=(255, 255, 200))
    else:
        from PIL import ImageFont
        font = ImageFont.load_default()
        draw.text((left, 40), ENGLISH.get(view.get("icon"), ""), font=font, fill=(255, 255, 255))
        draw.text((left, 90), "(Japanese font not found: sudo apt install fonts-noto-cjk)", font=font,
                  fill=(235, 235, 235))
    return np.asarray(image, dtype=np.uint8)


def _render_cv2(view, background, width, height):
    import cv2
    image = np.zeros((height, width, 3), dtype=np.uint8)
    image[:] = background
    cv2.putText(image, ENGLISH.get(view.get("icon"), ""), (height + 10, 90), cv2.FONT_HERSHEY_SIMPLEX,
                1.6, (255, 255, 255), 3)
    return image
