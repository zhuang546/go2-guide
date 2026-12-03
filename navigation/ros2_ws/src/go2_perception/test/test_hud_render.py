"""案内バナーの画像が全表示状態で描けることを確認する（ROS不要）。"""

from go2_perception.hud_render import HEIGHT, WIDTH, render


def test_render_every_icon_and_level():
    for icon in ("straight", "left", "right", "arriving", "hold", "arrived", "stopped", "idle", "planning"):
        for level in ("normal", "warn", "stop", "done"):
            image = render({"icon": icon, "title": "直進", "detail": "目的地 F03", "level": level,
                            "last_text": "直進します。"})
            assert image.shape == (HEIGHT, WIDTH, 3)
            assert image.dtype.name == "uint8"
            assert image.std() > 0          # 何か描かれている
