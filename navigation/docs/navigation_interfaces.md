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
| `PATH_STALE` | 経路更新停止 | 古い経路を破棄した |
| `NAVIGATION_STALE` | Nav2通信停止 | Actionの状態/feedbackが古い |
| `TF_UNAVAILABLE` | 姿勢不明 | TFが未取得または古い |

到着の最終判定はNav2（goal checker）が行います。`ARRIVING`は表示用です。
経路までの距離と残り経路長の合計でARRIVINGを判定します。
ActionがEXECUTINGでない間は方向案内を行いません。取消・終了・新goalで旧経路を破棄します。

### `/navigation/navigation_state`（std_msgs/msg/String、JSON、5Hz）

QoSはreliable/transient_local/depth 1です。TTSは毎回読み上げず必要な状態変化を扱います。

```json
{"navigation":"EXECUTING","motion":"REVERSING","motion_source":"odom","velocity":[-0.1,0.0,0.0],"command_intent":"REVERSING","guidance":"LEFT","behavior":[],"avoidance":"UNKNOWN","avoidance_evidence":null,"route_change_m":0.0,"feedback":{"distance_remaining_m":2.0,"number_of_recoveries":0},"goal_id":"...","stamp_sec":123.0}
```

- `navigation`はNavigateToPoseのstatusを観測します。SUCCEEDEDだけをARRIVEDとします。
- `motion`は新鮮なbase_frame基準のOdometry.twistを優先し、なければ教材のSportModeState.position/yaw差分で推定します。
  sourceはodom/sportmodestate_pose_delta/unavailableで区別します。どちらも欠測ならUNKNOWNです。
  STOPPED/REVERSING/ROTATING_LEFT/ROTATING_RIGHT/TURNING_LEFT/TURNING_RIGHT/MOVING_FORWARD/MOVING_LEFT/MOVING_RIGHTを使います。
- `command_intent`はcmd_velの指示であり、実際に動いた証拠ではありません。
  cmd_velがなければ授業のsport Request（Move/StopMove）を観測し、command_sourceで区別します。
- `behavior`はBTログのRUNNINGのSpin/BackUp/Wait（名前は設定可能）です。復旧原因までは示しません。
- `avoidance`はUNKNOWNまたはDETOUR_INFERREDです。新旧経路の横ずれと、最近のglobal costmapの旧経路占有/新経路非占有が根拠です。
  根拠成立後navigation_timeout秒だけ保持します。UNKNOWNは「回避していない」という意味ではありません。
- `feedback`は同じgoalの最後の残り距離と累積復旧回数です。通信断時はnavigationがNAVIGATION_STALEになります。

### `/navigation/obstacle_measurements`（std_msgs/msg/String、JSON、最大max_rate Hz）

通知距離・cooldownで間引く前の距離計算結果です。物体がない推論フレームではobjectsは空配列です。
画像/点群/校正/TFが成立せず推論しなかったフレームは配信しません。

```json
{"stamp_sec":123.0,"cloud_stamp_sec":123.02,"sync_delta_sec":0.02,"frame_id":"base_link","objects":[{"label":"chair","confidence":0.9,"distance_m":1.5,"bearing_deg":0.0,"side":"FRONT"}]}
```

`distance_check`はこのTopicと巻尺の基準距離を比較します。手順はMANUAL.mdにあります。

## 2. 入力

| 入力 | 型 | 既定のTopic | 提供元 |
|---|---|---|---|
| LiDAR点群 | sensor_msgs/msg/PointCloud2 | `/utlidar/cloud` | Go2（unitree_ros2） |
| カメラ画像 | sensor_msgs/msg/Image（rgb8/bgr8） | `/camera/image_raw` | 既存ドライバーまたはgo2_camera（SDK2） |
| カメラ内部パラメーター | sensor_msgs/msg/CameraInfo | `/camera/camera_info` | 実機用校正YAML/ドライバー |
| 経路 | nav_msgs/msg/Path | `/plan` | Nav2 planner_server |
| 実測運動 | nav_msgs/msg/Odometry | `/odom` | integration/localization（child_frame_idはbase_frame） |
| ネイティブ状態 | unitree_go/msg/SportModeState（任意依存） | `/sportmodestate` | 授業のunitree_ros2 |
| ネイティブ指令の観測 | unitree_api/msg/Request（任意依存） | `/api/sport/request` | 授業の操作プログラム（受動購読のみ） |
| 速度指令 | geometry_msgs/msg/Twist | `/cmd_vel` | Nav2/駆動系（観測のみ） |
| Nav2状態 | action_msgs/msg/GoalStatusArray | `/navigate_to_pose/_action/status` | Nav2 |
| Nav2 feedback | NavigateToPose feedback message | `/navigate_to_pose/_action/feedback` | Nav2 |
| 復旧動作 | nav2_msgs/msg/BehaviorTreeLog | `/behavior_tree_log` | Nav2 BT navigator |
| 障害物根拠 | nav_msgs/msg/OccupancyGrid | `/global_costmap/costmap` | Nav2（同じ経路frame） |
| TF | `base_link`→LiDAR、`base_link`→カメラoptical frame、`map`→`base_link` | `/tf`、`/tf_static` | integration（static TF）、経路担当（localization） |

Topic名は`perception.launch.py`の引数で変更できます。
Action名は`navigation_action`、raw/補正済み画像の選択は`image_is_rectified`で指定します。
raw画像はK/Dで内部補正、補正済み画像はP/Rで投影します。画像/CameraInfoの解像度・frameを一致させてください。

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
- 推定迂回(DETOUR_INFERRED)をどの文言で読み上げるか（観測事実は経路変更）
