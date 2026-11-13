# navigationモジュールのインターフェース（go2_perception）

他モジュール（interaction、integration、経路担当）との入出力の取り決めです。
変更する場合は関係者と相談し、この文書を更新します。

## 1. 出力

### `/navigation/obstacle_event`（std_msgs/msg/String）

前方に物体が現れたときに**1件ずつ**配信します。中身はJSON文字列です。
QoSはreliable、depth 10です。同じラベルは`cooldown`秒（既定10秒）以内には再配信しません。

```json
{"label": "chair", "confidence": 0.87, "distance_m": 1.42, "bearing_deg": 12.3, "side": "FRONT"}
```

| キー | 型 | 意味 |
|---|---|---|
| `label` | string | YOLO（COCO）のクラス名。例：`person`、`chair`、`dining table` |
| `confidence` | float | YOLOの信頼度（0〜1） |
| `distance_m` | float | ロボット中心から物体までの水平距離[m]（LiDAR点群から算出） |
| `bearing_deg` | float | 正面を0とした方位[度]。正が左、負が右 |
| `side` | string | `FRONT`（±15度以内）、`LEFT`、`RIGHT` |

interaction側での受信例：

```python
import json
from std_msgs.msg import String

def on_event(message: String):
    event = json.loads(message.data)
    # 例：event["label"] == "chair" → 「前方に椅子があります」を読み上げる
```

ラベルを日本語の文に直す処理は、interaction側で行う想定です。

### `/navigation/turn_direction`（std_msgs/msg/String）

現在の進行指示を、**変化したときだけ**配信します。QoSはtransient_local、depth 1です（後から購読しても最新の状態を受け取れます）。

| 値 | コンソール表示 | 意味 |
|---|---|---|
| `STRAIGHT` | 直進 | 経路が正面方向に続いている |
| `LEFT` | 左折 | 経路の先が正面から30度より左 |
| `RIGHT` | 右折 | 経路の先が正面から30度より右 |
| `ARRIVING` | まもなく到着 | 残りの経路が0.5m以下 |
| `NO_PATH` | 経路なし | 経路を受信していない |

到着の最終判定はNav2（goal checker）が行います。`ARRIVING`は表示用です。

## 2. 入力

| 入力 | 型 | 既定のTopic | 提供元 |
|---|---|---|---|
| LiDAR点群 | sensor_msgs/msg/PointCloud2 | `/utlidar/cloud` | Go2（unitree_ros2） |
| カメラ画像 | sensor_msgs/msg/Image（rgb8/bgr8） | `/camera/image_raw` | **未定**（integrationでアダプターが必要） |
| カメラ内部パラメーター | sensor_msgs/msg/CameraInfo | `/camera/camera_info` | **未定**（校正が必要） |
| 経路 | nav_msgs/msg/Path | `/plan` | Nav2 planner_server |
| TF | `base_link`→LiDAR、`base_link`→カメラoptical frame、`map`→`base_link` | `/tf`、`/tf_static` | integration（static TF）、経路担当（localization） |

Topic名は`perception.launch.py`の引数で変更できます。

## 3. 地図ファイル

`build_map`で教室の点群（PCD）から作成します。

- `classroom.pgm`：白＝自由、黒＝占有、灰＝不明
- `classroom.yaml`：map_server用。`mode: trinary`、`free_thresh: 0.1`、`occupied_thresh: 0.65`

地図の座標系は点群の座標系そのものです。localization（AMCLなど）も同じ地図を使ってください。

## 4. 経路担当への依頼：Nav2 costmapの設定

動的な障害物の地図への反映は、Nav2のcostmapで行います。
チームのNav2 YAMLのlocal costmap（必要ならglobal costmapにも）に、LiDAR点群を入力として追加します。

```yaml
local_costmap:
  local_costmap:
    ros__parameters:
      plugins: ["obstacle_layer", "inflation_layer"]
      obstacle_layer:
        plugin: "nav2_costmap_2d::ObstacleLayer"
        enabled: True
        min_obstacle_height: -1.0     # 層全体の高さフィルター（既定0.0）。下の値と矛盾させない
        max_obstacle_height: 2.0
        observation_sources: lidar
        lidar:
          topic: /utlidar/cloud
          data_type: "PointCloud2"
          min_obstacle_height: -0.20  # costmapのglobal frame（localならodom）のz基準
          max_obstacle_height: 0.60
          marking: True
          clearing: True
          obstacle_max_range: 2.5
          raytrace_max_range: 3.0
```

注意点：

- 高さのフィルターは、点群をcostmapの**global frame**（local costmapなら通常`odom`）へ変換した後のzで適用されます。
  `odom`の原点が床ではなく胴体の高さにある場合は、床が負のzになるので値を合わせてください。
- 層全体の`min_obstacle_height`（既定0.0）でも同じzで点を捨てます。床より上の障害物が0未満になる場合は、層全体の値も下げてください。
- ロボットの足跡（footprint）内の格子は、`footprint_clearing_enabled`（既定true）で空きに戻されます。
- AMCLはLaserScanを入力とするため、3D点群から2D LaserScanへの変換（例：pointcloud_to_laserscan）が別途必要です。

## 5. 未決定の事項

- Go2のカメラ画像をROSに流す方法、カメラの校正、取付位置（TF）
- LiDARとカメラの`base_link`からの取付位置の実測
- 教室点群のファイル形式（PCDか）と、床の高さ
- 通知文の言語・文言（interaction担当）
- 「迂回します」を読み上げる条件（現状は判定していない）
