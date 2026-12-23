# navigation：物体通知・進行方向表示・地図変換（go2_perception）

障害物担当が作成する`go2_perception`パッケージの説明です。
経路計画・経路追従・障害物回避は**走行エンジン**（`go2_mat_navigation/go2_local_nav.py`）が行います。
しくみ・実機での走らせ方・ログの読み方・シミュレーションは[docs/local_nav.md](docs/local_nav.md)にあります。
以前の**Nav2**は予備として残し、`GO2_NAV_ENGINE=nav2`で切り替えます。以下で「Nav2」と書いた動作のうち、
経路・Action・costmapのTopicは走行エンジンも同じ名前で出します。
このパッケージは、走行エンジンが行わない次の点を担当します。

| 機能 | 実行ファイル | 概要 |
|---|---|---|
| 物体通知 | `object_detector` | カメラ画像を常にYOLOで認識して注釈画像を配信し、LiDAR点群で距離が求まれば前方に現れた物体（例：椅子）をJSONで他ノードへ通知 |
| 障害物の案内 | `obstacle_arbiter` | 走行エンジンが塞がれて待っている間、人がいるか・物かを区別して案内イベントを出す（`person_stop: true`なら人の前で停止も行う） |
| カメラ入力 | `gst_camera` / `go2_camera` | GStreamer（マルチキャスト）またはSDK2でGo2前方カメラを`sensor_msgs/Image`にする |
| 内蔵回避の無効化 | `avoid_switch` | 起動中だけGo2内蔵の障害物回避を無効にし、終了時に元に戻す |
| カメラ検査 | `navigation/scripts/probe_go2_camera.sh` | 実機接続時に一度だけ、映像の取得方法を自動検査して結果ファイルを作る |
| 進行方向表示 | `turn_guide` | Nav2の経路とロボットの姿勢から「直進・左折・右折・まもなく到着」を判定し、Topic配信とコンソール表示 |
| 地図変換 | `build_map` | LiDARでスキャンした教室の点群（PCD）を、Nav2 map_serverが読める2D地図（PGM＋YAML）に変換 |

音声への変換（TTS）は行いません。通知文の作成と読み上げはinteraction担当のノードが行います。

ビルドから実行までのコマンドを順番にまとめたものは[MANUAL.md](MANUAL.md)、テストの詳細は[TESTING.md](TESTING.md)を参照してください。
Go2 EDUのカメラ接続、実機データ収集、距離精度評価、走行状態の確認手順は
[MANUAL.md](MANUAL.md)にまとめています。
目的地入力とLiDAR近接・方向通知を同時に試す入口は
`bash navigation/scripts/test_go2_navigation.sh --goal C03`です（既定は経路計画のみ）。
必要なNav2・TF・Scanと実機移動の手順は、MANUAL.mdの「目的地・障害物通知の統合実機テスト」を参照してください。
`bash navigation/scripts/collect_go2_session.sh`でTopic/設定/画像/点群/bagを自動収集できます。

## 全体の流れ

```text
                ┌─────────────── Nav2（経路担当が設定・起動）──────────────┐
地図(PGM+YAML) ─▶ map_server / AMCL ─▶ planner ─▶ /plan ─▶ controller ─▶ /cmd_vel ─▶ Go2
/utlidar/cloud ─▶ costmapのobstacle layer（動的な障害物の追加・削除）
                └──────────────────────────────────────────────────────────┘
                                          │/plan
/utlidar/cloud ─┐                         ▼
カメラ画像 ─────┼─▶ object_detector ─▶ /navigation/obstacle_event ─▶ interaction（TTS）
CameraInfo ─────┘    turn_guide ─────▶ /navigation/turn_direction ─▶ コンソール/他ノード

点群地図(PCD) ─▶ build_map（オフライン）─▶ 地図(PGM+YAML)
```

### 地図の動的な更新について

椅子などが現れたり消えたりしたときの地図の更新は、**Nav2のcostmapが行います**。
obstacle layerがLiDAR点群を受け取り、障害物のある格子を占有にし（marking）、
レーザーが通過した格子を空きに戻します（clearing）。
元の地図ファイルは変更しません。この更新に必要なのはNav2側の設定だけなので、
このパッケージには同じ処理を持たせていません。
設定例は[docs/navigation_interfaces.md](docs/navigation_interfaces.md)にあります。

## ファイル構成

```text
navigation/
├── README.md
├── scripts/collect_go2_session.sh    # Topic/設定/原始データを一括収集
├── TESTING.md                       # テスト・シミュレーションの方法
├── requirements.txt                 # pipで入れる依存（ultralytics、numpy<2）
├── ros2_ws/src/go2_obstacle_detection_sim/   # テスト・デモ専用（実機では使用しない）
└── ros2_ws/src/go2_perception/
    ├── package.xml / setup.py / setup.cfg / resource/
    ├── config/perception.yaml       # パラメーター（実測前の例示値）
    ├── launch/perception.launch.py  # object_detectorとturn_guideを起動
    ├── go2_perception/
    │   ├── geometry.py              # 座標変換、点群の切り出し、画素→方位、枠→距離（ROS非依存）
    │   ├── detection.py             # 画像変換、通知JSON、再通知の抑制（ROS非依存）
    │   ├── guidance.py              # 直進・左折・右折の判定（ROS非依存）
    │   ├── map_builder.py           # PCD→PGM+YAML変換（ROS非依存、build_mapの本体）
    │   ├── object_detector_node.py  # ROSノード：物体通知
    │   └── turn_guide_node.py       # ROSノード：進行方向表示
    └── test/                        # 上のROS非依存モジュールの単体テスト
```

## 処理の詳細

### object_detector（物体通知）

1. `image`を受け取るたびに（最大`max_rate`回/秒）YOLOで推論します。カメラ画像だけで動きます。
   全物体を`detections`（JSON）に、枠と英語ラベルを描いた画像を`detection_image`に配信します。
2. 校正（CameraInfoのK、または`calibration_file`）・カメラ/LiDARのTF・受信から`cloud_timeout`秒以内の
   `cloud`が揃ったときだけ、点群を`base_link`へ変換して床・高すぎる点・遠方・自分の体を除き、
   画像へ投影して各物体に距離と方位を加えます。距離の求め方（カメラとLiDARの融合）：
   - セグメンテーションのモデル（既定`yolo11n-seg.pt`）では、物体の輪郭（マスク）上に投影された点だけを使う
     （枠内でも背景・手前の別物体の点は使わない）。各物体に`segmented`（マスクを使ったか）を付ける。
   - 検出だけのモデル（`*.pt`）では、枠の端は背景が多いので、枠の中央（横`fusion_box_width`、縦`fusion_box_height`の割合）に入る点だけを使う。
   - 点を距離で群に分け（`fusion_cluster_gap`以上離れたら別の群。人と後ろの壁を分ける）、
     `fusion_min_points`以上ある最も近い群の距離・方位の**中央値**を使う（最近点1つや平均は雑音・背景に弱い）。
   - 点群は画像の時刻（−`image_latency`）に最も近いものを選び、`fusion_sync_tolerance`秒以内でなければ使わない。
     点群の時刻はgo2_restamp.py（マット側）がPCの時計へ直したもの（`/go2_nav/cloud`）を前提とする。
   - 各物体に`distance_valid`（距離が求まったか）と`lidar_points`（使った点の数）を付ける。
   - `draw_lidar_points`がtrueなら、投影した点を検出画像に描く（近いほど赤）。校正が合っているかの確認用。
   raw画像はK/Dで歪み補正し、補正済み画像は`image_is_rectified:=true`でP/Rを使います。
3. 距離が求まった`labels`の物体は`obstacle_measurements`にも配信します。
4. 距離が`announce_distance`以下、方位が正面から`front_angle_deg`以内、かつ
   同じラベルを`cooldown`秒以内に通知していなければ、`obstacle_event`に1件配信します。

距離を求められない場合（未校正、点群がない・古い、枠の方向に点がない）は`obstacle_event`を出しません。
カメラだけでは物体までの距離が分からず、「近くに現れた」と判断できないためです。

### obstacle_arbiter（障害物の案内・人の前での停止）

既定（`person_stop: false`）では停止も減速もしません。走行エンジンが塞がれて1秒以上待っているときだけ、近くに人がいれば
`MOVING_OBSTACLE`、いなければ`STATIC_OBSTACLE`を出し、動き出したら`PATH_CLEAR`を出します。
通路の脇に座っている人でも止まり続けたため、カメラでの停止はやめました（2026-12-16実機：約45秒）。

以下は`person_stop: true`のときの動作です。`navigation/scripts/test_go2_navigation.sh --enable-detector`は、
Go2の内蔵回避を切って走るため、設定によらずこちらで動きます。

- 前方の通路に人がいれば`/navigation/hold`をtrueにし、`/navigation/guide_event`へ`MOVING_OBSTACLE`を出します。
  `go2_velocity_bridge.py`はholdの間Go2を停止させます（Nav2のgoalは残るので、再開時は続きから進みます）。
  人が`clear_time`秒いなくなればholdをfalseにして`PATH_CLEAR`を出します。
- 停止距離`stop_distance`（perception.yamlで0.65 m）は機体の**前端**からの空きです。LiDARの距離はbase_link基準なので、
  `front_offset`（base_linkから前端まで、既定0.35 m）を引いて比べます（base_linkからのLiDAR距離1.0 m以内で停止）。
- 停止に使うのは、カメラとLiDARを対応付けて距離が求まった人だけです（前端から`stop_distance`以内、左右`corridor_half_width`以内、
  かつ枠の中心が画像中央の`center_fraction`以内）。画像だけの人や、LiDARの前方距離だけ（人以外の物体かもしれない）では止まりません。
  通路上の最も近い人の距離は直近`person_distance_frames`回（既定3）の中央値を使い、1フレームだけの外れ値で止まらないようにします。
- 人以外（YOLOが知らない箱も含む）はNav2のcostmapが迂回します。turn_guideが推定した迂回の原因地点
  （`navigation_state.detour_obstacle`）に`static_announce_distance`以内まで近づき、近くに人がいなければ
  `STATIC_OBSTACLE`を1回出します。costmapから占有が消えた地点（人が去った等）は通知しません。
- イベント名はinteraction（`dialogue.py`の`on_navigation_event`）と同じです。読み上げは
  [integration/obstacle_voice.py](../integration/README.md)が行います。

### turn_guide（進行方向表示）

1. Nav2のNavigateToPose ActionがEXECUTINGの間、`/plan`（nav_msgs/Path）を受け取ります。
2. TFで経路と同じframe（通常`map`）でのロボットの位置と向きを求めます。
3. 経路上でロボットに最も近い点から`lookahead`m先の点を目標とし、
   ロボットの正面から`turn_angle_deg`より左なら`LEFT`、右なら`RIGHT`、それ以外は`STRAIGHT`とします。
4. 経路までの距離と残り経路長の合計が`arrive_distance`以下なら`ARRIVING`とします。
5. 方向の変化を配信します。終了・取消・新goalでは旧経路を消し、経路/Action/TFの不調も状態として通知します。
6. 別の`navigation_state`へ5HzでAction状態・実測odomの運動・速度指令・BTの復旧動作をJSON配信します。
   global costmapで旧経路が塞がれ、新経路が開き、横ずれが閾値を超える場合だけ短時間`DETOUR_INFERRED`を出します。
   これは迂回の推定であり、Nav2が保証する実行状態ではありません。

Nav2の経路はおよそ1 Hzで再計画されるため、障害物を迂回する経路に変わると表示も変わります。

### build_map（地図変換）

点群のzが「床からの高さ」になるように`--floor-z`で床の高さを指定します。
変換規則は次のとおりです。

- 床付近（±`--floor-tolerance`）の点がある格子 → 自由（白）
- 床から`--min-height`〜`--max-height`の点が`--min-points`個以上ある格子 → 占有（黒）
- どちらでもない格子 → 不明（灰）

## 前提（入力の条件）

- **TF**：`base_link`→LiDARのframe（例：`utlidar_lidar`）と、`base_link`→カメラのoptical frameが必要です。
  センサーは胴体に固定されている前提で、取付位置を実測してstatic TFとして配信します。
  経路表示には`map`→`base_link`（localization）も必要です。
- **カメラ**：`sensor_msgs/Image`（`rgb8`または`bgr8`）と、校正済みの`CameraInfo`（`k`の`fx`、`fy`が正）が必要です。
  `header.frame_id`はx右・y下・z前のoptical frameにします。
  既存のROSカメラドライバー、または追加した`go2_camera`（公式SDK2の任意依存）を使えます。
  未校正モードは画像収集専用です。実機の校正値・センサーTFは別途確認してください。
- **カメラとLiDARの融合の校正（実機が必要）**：既定では代用値を使います。内部パラメーターは別のGo2で求めた値
  （`config/go2_front_camera_720.yaml`）、取付位置はUnitree公式URDFの値（`config/go2_field.yaml`の`camera_*`）です。
  この機体での実測ではないので、校正できたら置き換えます。`calibration_file:=`（空）で融合を止めると、人では停止しません。
  1. 内部パラメーター：チェッカーボードを映して`ros2 run camera_calibration cameracalibrator`等でK/Dを求め、
     ROS camera_calibration形式のYAMLを`calibration_file`に指定する（640x360配信でも縦横比が同じなら自動で換算）。
  2. 外部パラメーター：`base_link`→カメラのoptical frameのstatic TFを、取付位置の実測値（x, y, z, roll, pitch, yaw）で配信する。
  3. 確認：人を1 m・2 m・3 mに立たせ、RVizの検出画像で投影点（`draw_lidar_points`）が人の上に乗るか、
     `/navigation/detections`の`distance_m`が実距離と合うかを見る。ずれる場合は2.の角度を調整する。
     歩きながらずれる場合は`image_latency`（画像の遅れ）を0.1〜0.3秒で調整する。
- **実測運動**：`/odom`の`child_frame_id`は`base_frame`、twistはその座標系の速度とします。
  新鮮なodomがなければ、授業教材の`/sportmodestate`のposition/yaw差分を通知専用に利用します。
  どちらも得られなければ停止と推測せず`UNKNOWN`を出します。標準odom/TFを生成するものではありません。
- **点群**：LiDAR点群は`/utlidar/cloud`、frameは`utlidar_lidar`です（2026-11-18の実機収集で確認）。
  Go2は`/tf`を配信しないため、`base_link`→`utlidar_lidar`のstatic TFが別途必要です。
  値と配信コマンドは[docs/navigation_interfaces.md](docs/navigation_interfaces.md)の「実機で確認した入力」にあります。
- **地図の点群**：z軸が鉛直上向き、単位m、`DATA ascii`または`DATA binary`のPCD。

## セットアップ（Ubuntu 22.04 / ROS 2 Humble）

以下の`~/hackaton_proj/go2-guide`はリポジトリのクローン先の例です。各自のクローン先に読み替えてください。

チームの方針どおり、pipで入れるライブラリはuvの仮想環境（`navigation/.venv`）に入れます。
uvが未導入なら`curl -LsSf https://astral.sh/uv/install.sh | sh`で導入します。

```bash
source /opt/ros/humble/setup.bash
cd ~/hackaton_proj/go2-guide/navigation

# apt側の依存（ROSパッケージ）
cd ros2_ws
sudo rosdep init   # 初回のみ。既に初期化済みならエラーになるが問題ない
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro humble -y
cd ..

# pip側の依存（ultralytics、numpy<2）はuvの仮想環境に入れる
uv venv --python /usr/bin/python3 --system-site-packages .venv
source .venv/bin/activate
uv pip install -r requirements.txt

# 仮想環境のPythonでcolconを実行してビルドする
cd ros2_ws
python -m colcon build --symlink-install --packages-select go2_perception
source install/setup.bash
```

ROSと仮想環境を組み合わせるため、次の3点を守ります。

| 指定 | 理由 |
|---|---|
| `--python /usr/bin/python3` | apt版ROS 2 Humbleは、Ubuntu 22.04のシステムPython 3.10向けにビルドされている。uvが別バージョンのPythonを選ぶと`rclpy`を読み込めない |
| `--system-site-packages` | aptで入れたcolcon・pytest・PyYAMLなどを仮想環境からも使えるようにする |
| `python -m colcon build` | ビルドした実行ファイルが仮想環境のPythonで起動されるようにする。`colcon build`（システムのPython）でビルドすると、`ros2 run`/`ros2 launch`の実行時に`ultralytics`が見つからない |

`.venv`は`ros2_ws`の外にあるのでcolconの探索対象にならず、`.gitignore`でコミット対象からも外れています。
新しい端末では`source /opt/ros/humble/setup.bash`、`source navigation/.venv/bin/activate`、`source navigation/ros2_ws/install/setup.bash`の順に実行します。

テスト（仮想環境を有効にした状態で）：

```bash
python -m colcon test --packages-select go2_perception --event-handlers console_direct+
colcon test-result --verbose
```

## 実行

```bash
# 物体通知と進行方向表示（Topic名は実機に合わせる）
ros2 launch go2_perception perception.launch.py \
  cloud_topic:=/utlidar/cloud \
  odom_topic:=/utlidar/robot_odom \
  image_topic:=/camera/image_raw \
  camera_info_topic:=/camera/camera_info \
  plan_topic:=/plan

# 別の端末で出力を確認
ros2 topic echo /navigation/obstacle_event
ros2 topic echo /navigation/turn_direction
```

カメラの準備ができていないときは、進行方向表示だけを起動できます。

```bash
ros2 run go2_perception turn_guide --ros-args -r plan:=/plan
```

地図変換：

```bash
# 床の高さの見当をつける（zの1, 5, 50, 95, 99パーセンタイル）
python3 -c "import sys, numpy as np; from go2_perception.map_builder import read_pcd; \
print(np.percentile(read_pcd(sys.argv[1])[:, 2], [1, 5, 50, 95, 99]))" ~/maps/classroom.pcd

ros2 run go2_perception build_map ~/maps/classroom.pcd ~/maps/classroom --floor-z 0.0
# → ~/maps/classroom.pgm と ~/maps/classroom.yaml（Nav2のmap引数に渡す）
```

初回のYOLO起動時は、モデルの重み（`yolo11n-seg.pt`）をインターネットから取得します。

## パラメーター

`config/perception.yaml`の値は**実測前の例示値**です。Go2の寸法とセンサーの取付位置に合わせて変更してください。

| ノード | 名前 | 既定値 | 意味 |
|---|---|---|---|
| object_detector | `base_frame` | `base_link` | 距離・方位の基準座標系 |
| | `model` | `yolo11n-seg.pt` | Ultralyticsのモデル（セグメンテーション） |
| | `confidence` | 0.5 | YOLOの信頼度の下限 |
| | `labels` | person, chair ほか | 通知するCOCOクラス名 |
| | `max_rate` | 5.0 | 推論の最大回数/秒 |
| | `cloud_timeout` | 0.5 | これより古い点群は使わない[s] |
| | `min_z` / `max_z` | -0.26 / 0.60 | 障害物とみなす高さ（base_frame基準）[m]。`min_z`は実機の床（z≈-0.365）+約0.10m |
| | `max_range` | 5.0 | 使う点の最大水平距離[m] |
| | `self_box` | [-0.40, 0.40, -0.20, 0.20] | 自分の体とみなすx/yの範囲[m] |
| | `announce_distance` | 2.0 | 通知する最大距離[m] |
| | `front_angle_deg` | 35.0 | 通知する正面からの最大角度[度] |
| | `cooldown` | 10.0 | 同じラベルを再通知するまで[s] |
| turn_guide | `lookahead` | 1.5 | 経路上で何m先を見るか |
| | `turn_angle_deg` | 30.0 | 左折・右折とするずれ[度] |
| | `arrive_distance` | 1.5 | ARRIVINGとする残り距離[m] |
| | `rate` | 5.0 | 判定の回数/秒 |

## 制限事項

- 物体の距離は「画像へ投影して枠内に入る最近点」です。前景の別物体や雑音との対応は誤る可能性があります。
- LiDAR点群がまばらだと、細い椅子の脚などに点が当たらず通知されないことがあります。
- 床は平らと仮定しています。段差・階段・下り段差は判定しません。
- 同じラベルは`cooldown`の間、別の個体でも通知しません。地図に元からある椅子も、近づけば通知します。
- 迂回は経路変更とcostmapを根拠にした推定だけです。局所回避をすべて検出するものではありません。
- 進行方向は現在の向きと経路のずれで判定します。「10m先で右折」のような予告はしません。
- 本プロジェクトは教育用の試作であり、視覚障害者の実際の単独歩行を支援する機器として使用してはいけません。

## 検証状況

- 純粋な計算のテストと、Humbleの実メッセージ/TFを使うノード回帰テストを`test/`に用意しています。
- Go2実機・実際のカメラSDK通信・実センサー距離精度は未検証です。実機セッションの手順で確認してください。

実機データを反映したカメラなしの検査は`bash navigation/scripts/test_go2_field.sh 60`です。
既知のLiDAR TF・混合型点群・受信時刻の鮮度判定を使い、近接通知と結果の一括保存を行います。
手順と未検証事項は[MANUAL.mdの次回検査](MANUAL.md#7-次回のlan接続で実際に検査する2026-11-18のデータを反映)を参照してください。
