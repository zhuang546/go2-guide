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
| `PATH_STALE` | 経路更新停止 | 古い経路を破棄した（`path_timeout`が正のときだけ。案内の設定は0で、走行中は経路を使い続ける） |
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
- `detour_obstacle`は迂回の原因と推定した旧経路上の最初の占有点`{"x","y","frame_id","distance_m"}`、またはnullです。
  `distance_m`はロボットからの直線距離です。global costmapでその点の占有が消えたら（人が去った等）nullに戻します。

### `/navigation/obstacle_measurements`（std_msgs/msg/String、JSON、最大max_rate Hz）

通知距離・cooldownで間引く前の距離計算結果です。物体がない推論フレームではobjectsは空配列です。
点群/校正/TFが成立せず距離を計算しなかったフレームは配信しません。
`sync_delta_sec`はheader時刻の差（Go2のクロックずれを含む参考値）、`cloud_receive_age_sec`は点群の受信からの経過です。

```json
{"stamp_sec":123.0,"cloud_stamp_sec":123.02,"sync_delta_sec":0.02,"cloud_receive_age_sec":0.05,"frame_id":"base_link","objects":[{"label":"chair","confidence":0.9,"distance_m":1.5,"bearing_deg":0.0,"side":"FRONT"}]}
```

`distance_check`はこのTopicと巻尺の基準距離を比較します。手順はMANUAL.mdにあります。

### `/navigation/detections`（std_msgs/String、JSON、最大max_rate Hz）

YOLOの推論ごとに全物体を配信します。カメラ画像だけで出ます。距離が求まった物体だけ`distance_m`・`bearing_deg`・`side`を持ちます。
`bbox`は推論に使った画像（歪み補正後）の画素`[x1, y1, x2, y2]`です。

```json
{"stamp_sec":123.0,"frame_id":"go2_camera_optical_frame","width":1280,"height":720,"distance_available":false,"objects":[{"label":"person","confidence":0.88,"bbox":[500.0,120.0,700.0,690.0]}]}
```

### `/navigation/detection_image`（sensor_msgs/Image、bgr8、reliable depth 2）

枠と英語のCOCOラベルを描いた画像です。RVizのImage表示（`rviz/go2_demo.rviz`）や`rqt_image_view`で見ます。

### `/navigation/guide_event`（std_msgs/String、イベント名のみ）

`obstacle_arbiter`が出す案内イベントです。値はinteractionの`DialogueController.on_navigation_event`と同じ語彙です。
NavigateToPoseがEXECUTINGの間だけ出します。

| 値 | 条件 | 読み上げ（interactionのMESSAGES、en） |
|---|---|---|
| `MOVING_OBSTACLE` | 走行エンジンが塞がれて待っていて、近くに人がいる（`person_stop: true`では、前方の通路に人がいて停止した） | Someone is passing. Please stop and wait. |
| `PATH_CLEAR` | `MOVING_OBSTACLE`の後、再び動き出した | Let's continue. |
| `STATIC_OBSTACLE` | 走行エンジンが塞がれて待っていて、近くに人がいない。または、人以外の障害物による迂回地点に`static_announce_distance`以内まで近づいた | There's an obstacle ahead. Please go around it carefully. |

### `/navigation/hold`（std_msgs/Bool、5Hz）

既定（`person_stop: false`）では常にfalseです。
trueの間、`go2_velocity_bridge.py`はGo2を停止させます（Nav2のgoalは取り消しません）。
bridgeは最後に受けた値を保つので、arbiterが止まってもhold中なら停止のままです。
Nav2のprogress checkerは`movement_time_allowance=30`秒なので、30秒を超えて待つとgoalは失敗になります。

### `/navigation/obstacle_guard`（std_msgs/String、JSON、5Hz、transient_local）

`status`はOK/NO_DATA/CAMERA_STALEです。CAMERA_STALEでも停止中なら停止を保ちます。
`navigate.py --enable-detector`では、statusがOKでない間は目的地を受け付けず、移動中なら取り消します。

### `/navigation/builtin_avoid`（std_msgs/String、JSON、transient_local）

`avoid_switch`の状態（WAITING_RESPONSE/DISABLING/DISABLED/ERROR/UNAVAILABLE、original_enable、current_enable）です。
unitree_sdk2_pythonの`go2/obstacles_avoid`と同じAPI（SwitchSet=1001 `{"enable": false}`、SwitchGet=1002）を
`/api/obstacles_avoid/request`へ送ります。終了時は起動前に有効だった場合だけ有効に戻します。

## 2. 入力

| 入力 | 型 | 既定のTopic | 提供元 |
|---|---|---|---|
| LiDAR点群 | sensor_msgs/msg/PointCloud2 | `/utlidar/cloud` | Go2（unitree_ros2） |
| カメラ画像 | sensor_msgs/msg/Image（rgb8/bgr8） | `/camera/image_raw` | 既存ドライバーまたはgo2_camera（SDK2） |
| カメラ内部パラメーター | sensor_msgs/msg/CameraInfo | `/camera/camera_info` | 実機用校正YAML/ドライバー |
| 経路 | nav_msgs/msg/Path | `/plan` | 走行エンジン（nav2ではplanner_server） |
| 実測運動 | nav_msgs/msg/Odometry | `/odom` | integration/localization（child_frame_idはbase_frame） |
| ネイティブ状態 | unitree_go/msg/SportModeState（任意依存） | `/sportmodestate` | 授業のunitree_ros2 |
| ネイティブ指令の観測 | unitree_api/msg/Request（任意依存） | `/api/sport/request` | 授業の操作プログラム（受動購読のみ） |
| 速度指令 | geometry_msgs/msg/Twist | `/cmd_vel` | 走行エンジン（nav2ではcontroller。観測のみ） |
| 走行の状態 | action_msgs/msg/GoalStatusArray | `/navigate_to_pose/_action/status` | 走行エンジン／Nav2 |
| 走行のfeedback | NavigateToPose feedback message | `/navigate_to_pose/_action/feedback` | 走行エンジン／Nav2 |
| 復旧動作 | nav2_msgs/msg/BehaviorTreeLog | `/behavior_tree_log` | Nav2 BT navigator（走行エンジンは出さない） |
| 障害物根拠 | nav_msgs/msg/OccupancyGrid | `/global_costmap/costmap` | 走行エンジン／Nav2（同じ経路frame） |
| TF | `base_link`→LiDAR、`base_link`→カメラoptical frame、`map`→`base_link` | `/tf`、`/tf_static` | integration（static TF）、経路担当（localization） |

Topic名は`perception.launch.py`の引数で変更できます。
Action名は`navigation_action`、raw/補正済み画像の選択は`image_is_rectified`で指定します。
raw画像はK/Dで内部補正、補正済み画像はP/Rで投影します。画像/CameraInfoの解像度・frameを一致させてください。

### 実機で確認した入力（2026-11-18）

`navigation/bags/survey_20261118T052921782432Z`、`survey_20261118T053910447595Z`、`survey_20261118T055221944777Z`（各60秒、静止・起立）の結果です。
再解析結果は[field_validation_20261118.json](field_validation_20261118.json)に保存しています。
各フレームの対応点を抽出してfloat64で変換を当てはめ、床平面はRANSACで推定しました。
床の原点zは-0.36646 / -0.36528 / -0.36644m、傾きは約0.8〜0.9°です。

| 項目 | 確認結果 |
|---|---|
| LiDAR点群 | `/utlidar/cloud`、frame `utlidar_lidar`、約15Hz、約4,200点。fieldはx/y/z/intensity（float32）、ring（uint16）、time（float32） |
| Go2内部の変換済み点群 | `/utlidar/cloud_base`（frame `base_link`）は`/utlidar/cloud`の部分集合。0.8〜1.5mにある障害物高さの点の約45%が非公開の条件で除かれるため、物体距離には使わない |
| TF | `/tf`・`/tf_static`は配信されていない。下記のstatic TFの配信が必要 |
| `base_link`→`utlidar_lidar` | translation ≈(0.282160, 0, 0)m。float64で再推定した値を`config/go2_field.yaml`に格納 |
| 床の高さ | `base_link`基準でz≈-0.366m。`min_z=-0.26`は床の約0.10m上を下限とする |
| 実測運動 | `/utlidar/robot_odom`（nav_msgs/Odometry、frame `odom`、child `base_link`、約150Hz）。`odom_topic:=/utlidar/robot_odom`で使える。静止時の`base_link`のzは0.315 |
| ネイティブ状態 | `/sportmodestate`（約300Hz）、`/lf/sportmodestate`（約20Hz） |
| カメラ | 今回の収集ではsensor_msgs/Imageは未取得。SDKはVideoClient初期化でDDS_RETCODE_BAD_PARAMETER。ROS初期化後の失敗は記録されたが、同一プロセスが原因かは未確定。関連報告: [#64](https://github.com/unitreerobotics/unitree_sdk2_python/issues/64)、[#82](https://github.com/unitreerobotics/unitree_sdk2_python/issues/82)、[#118](https://github.com/unitreerobotics/unitree_sdk2_python/issues/118) |
| 時刻 | Go2のheaderはPC受信時刻より約0.21〜1.83秒先。セッションごと・収集中にも差が変わるため固定補正値は使わない |
| 前方映像の原データ | `/frontvideostream`（unitree_go/msg/Go2FrontVideoData：time_frame、video720p/360p/180pのuint8配列）がある。配信の有無と符号化形式は未確認。次回の収集からbagに記録する |
| 内蔵の障害物回避 | `/api/obstacles_avoid/response`が`{"enable":true}`を返していた（有効） |

`base_link`→`utlidar_lidar`は同じheader時刻のcloud/cloud_baseのtime・ring・intensityが一致する点から逆算しました。
3本で合計4,191,736組を識別し、各フレームを間引いた対応点で変換を当てはめました。
評価した対応点の最大残差は約0.004mm以下です。これは内部変換の再現誤差で、実物の距離精度ではありません。
Go2が内部で使う変換と一致しますが、巻尺で取付位置を実測した値ではありません。
static TFの配信例（Humble）：

```bash
ros2 run tf2_ros static_transform_publisher \
  --x 0.282160 --y 0.0 --z 0.0 \
  --qx -0.871312 --qy 0.473081 --qz -0.114619 --qw 0.062233 \
  --frame-id base_link --child-frame-id utlidar_lidar
```

### `/navigation/proximity`（std_msgs/String、5Hz、LiDARのみ）

`go2_field.launch.py`で起動します。statusはNO_DATA/TF_UNAVAILABLE/OK/STALEです。
OKの場合、sectors.front/left/rightにpoint_count・distance_m・nearを出します。
前方は±35°、左右はその外側から±90°まで。既定距離は2mで、距離は領域内の3番目に近い点です。
3点未満ならdistance_m/nearはnullです。「障害物なし」「安全」とは解釈しません。
物体名の識別も速度指令も行いません。カメラなしで点群・TF・床フィルターを検査する出力です。

新鮮さはmonotonic受信時刻で判定し、元のheaderとheader_age_secを保持します。
header_time_status=FUTURE_UNSYNC/OLD_OR_DELAYEDはクロック問題の目印です。
この受信時刻方式をカメラとの撮影時刻同期やNav2 TFの代わりには使いません。
同launchの運動表示も`odom_use_received_time=true`で受信を基準にし、odom_header_age_secを報告します。
汎用turn_guideの既定値はfalseで、従来のheader時刻検査を保持しています。

## 3. 地図ファイル

`build_map`で教室の点群（PCD）から作成します。

- `classroom.pgm`：白＝自由、黒＝占有、灰＝不明
- `classroom.yaml`：map_server用。`mode: trinary`、`free_thresh: 0.1`、`occupied_thresh: 0.65`

地図の座標系は点群の座標系そのものです。localization（AMCLなど）も同じ地図を使ってください。

## 4. 経路担当への依頼：Nav2 costmapの設定

既定の走行エンジン（[local_nav.md](local_nav.md)）はLiDARの点群を直接使うため、この設定は`GO2_NAV_ENGINE=nav2`のときだけ使います。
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
          min_obstacle_height: 0.05   # odom基準。実機の床はodomでz≈-0.05（base_link 0.315 − 床0.365）
          max_obstacle_height: 0.90   # base_linkから約0.60m上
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

- Go2のカメラ画像をROSに流す方法。`navigation/scripts/probe_go2_camera.sh`の結果で確定する
  （GStreamerマルチキャスト／`/frontvideostream`／SDK2／WebRTC）。カメラの校正、取付位置（TF）
- カメラの内部パラメーター・取付位置は代用値（別のGo2の校正値とURDF）。実機での投影の確認は未実施
- `/api/obstacles_avoid/request`が授業のunitree_ros2で受け付けられるか（実機で未確認）
- カメラの`base_link`からの取付位置の実測（LiDARはGo2内部の値を上に記録。物理的な実測は未実施）
- `base_link`→`utlidar_lidar`のstatic TFと`odom`→`base_link`のTFを誰が配信するか（Go2は`/tf`を配信しない）
- costmapの高さの値は静止時の1回分の測定から決めたもの。`odom`の原点が起動ごとに同じかは未確認
- 右側面（y≈-0.25m、z≈-0.2m）に常に点がある。LANケーブルなのか体の一部なのかは未確認のため、`self_box`は変更していない
- 教室点群のファイル形式（PCDか）と、床の高さ
- 通知文の言語・文言（interaction担当）
- 推定迂回(DETOUR_INFERRED)をどの文言で読み上げるか（観測事実は経路変更）
