# go2_guide：Go2案内ロボットの統合起動

出発マットと目的地マットを指定すると、1つのコマンドで次をまとめて起動し、Go2が目的地まで移動します。

| 担当 | 起動されるもの |
|---|---|
| 経路生成・走行（go2_mat_navigation） | LiDAR TF・Scan・Odometry TF、初期位置、Nav2、GO2移動変換（Sportリース） |
| 障害物（go2_perception） | カメラ・YOLO、人の前での一時停止、人以外の障害物の手前での減速、進行方向の判定、案内の文言と画面 |
| 表示 | RViz（地図・経路・LiDAR・YOLO映像・「直進」「左折」などの日本語の案内バナー） |
| 音声（integration / interaction） | 進行方向・障害物・到着の日本語の読み上げ（Go2スピーカー。WebRTCは1接続） |

## 使い方

```bash
bash scripts/setup_once.sh                         # clone後に一度だけ（下の「初回だけの準備」をまとめて行う）
bash scripts/run_guide.sh D10 F03                 # 環境の読み込み・必要ならビルド・起動を1コマンドで
```

`run_guide.sh`の引数はそのまま`ros2 run go2_guide guide`に渡ります。同じ端末で続けて使う場合：

```bash
source scripts/env_go2.sh                          # venv・ROS・unitree_ros2・Cyclone DDSのNIC・ワークスペース
go2_build_if_needed                                # ソースを変えたとき（未ビルド・古い場合だけビルド）

ros2 run go2_guide guide D10 F03                  # D10の中心・図の右向き(0度)から出発しF03へ
ros2 run go2_guide guide D10 F03 --start-yaw 90   # 出発時の向き（0=図の右、90=図の上、180=図の左）
ros2 run go2_guide guide D10 F03 --plan-only      # 経路計算・表示だけ（機体は動かない）
ros2 run go2_guide guide D10                      # 目的地なし：待機し、音声対話・画面・端末の入力で行き先を受け付ける
```

- 目的地を付けない場合は起動したまま待機し、案内を何度でも繰り返せます。音声対話の画面は`http://127.0.0.1:8765`
  （`--dialogue-port`で変更）。端末に`J23`のようにマット番号を入力しても走り、`停止`で止まり、`終了`で終わります。
  音声は`integration/guide_session.py`が対話と走行中の案内の両方を受け持ちます（[integration/README.md](../../../../integration/README.md)）。

- 実行前にGo2の基準点を出発マットの中心に置き、`--start-yaw`の向きで停止させます（この方式はAMCLを使わず、
  指定した初期位置を基準にオドメトリを地図へ変換します）。
- 既存のNav2・SLAM・Scan/TF・WebRTC音声プログラム・スマホアプリは終了しておきます。
- 終了はCtrl+C（Nav2の取消とGo2の停止の後、全プロセスを終了）。リモコンで停止できる人を必ず配置します。
- 主なオプション：`--voice go2|local|none`、`--no-rviz`、`--camera gst|sdk2|none`、`--network-interface`、
  `--use-existing-inputs`、`--dry-run`（実行するコマンドの表示だけ）。Go2内蔵の障害物回避は安全装置として常に有効のまま（実機走行中も無効にしない）。

## 初回だけの準備（scripts/setup_once.shが行う内容）

- aptパッケージ（Nav2・pointcloud_to_laserscan・Cyclone DDS・GStreamer・ffmpeg・Noto CJKフォント等）
- `~/unitree_ros2`の取得とビルド（場所は`scripts/go2_local.env`の`UNITREE_ROS2_DIR`で変更可）
- `navigation/.venv`（`--system-site-packages`）と`navigation/requirements.txt`・`interaction/go2_voice/requirements.txt`
- `scripts/go2_local.env`（NIC名）と`interaction/go2_voice/.env`（Go2接続・OpenRouterのキー）の作成と確認
- `yolo11n-seg.pt`の取得、`go2_perception`・`go2_guide`のビルド、日本語の案内音声の作成

案内音声を手動で作る場合（OpenRouterのキーを`interaction/go2_voice/.env`に、ffmpegが必要）：

```bash
ros2 run go2_guide guide_voice prepare
ros2 run go2_guide guide_voice check
```

画面の日本語にはNoto CJKフォントを使います（ない場合は英語で表示：`sudo apt install fonts-noto-cjk`）。
音声の文言は`go2_perception/announcer.py`の`PHRASES`です。変更したら`prepare`をやり直します（`run_guide.sh`はWAVの不足・文言の変更を見つけると、キーとffmpegがあれば自動で`prepare`します）。

PCとGo2の時計は合わせなくて構いません。Go2の点群（`/utlidar/cloud`）とオドメトリ（`/utlidar/robot_odom`）は
`go2_mat_navigation/go2_restamp.py`が、直近5秒の「PCの受信時刻 − Go2の時刻」の最小値（時計の差＋最小の伝送遅延）で
PCの時計へ直し、`/go2_nav/cloud`・`/go2_nav/odom`として配信します。Nav2・Scan・TF・カメラとの対応付けはこちらを使います
（以前のように`sudo date`で時計を合わせる必要はありません）。ずれを測るだけなら`bash scripts/sync_clock_to_go2.sh --check`。

`run_guide.sh`は起動前にGo2（`GO2_ROBOT_IP`→`.env`の`UNITREE_ROBOT_IP`→`192.168.123.161`）へのpingと、音声を使う場合はWebRTC接続口（9991/8081）を確かめ、届かなければ対処法を表示して止まります。
Parallels上ではUSB-LAN（r8152）が送信タイムアウト・USBリセットで固まることがあり、そのまま走らせると「障害物監視の入力・TFを確認してください: NO_DATA」や音声の`LocalSignalingPortError`で途中中止になります。
Parallelsの「デバイス → USB と Bluetooth」でUSB-LANを接続し直してください（確認を飛ばす場合は`GO2_SKIP_LINK_CHECK=1`）。音声のWebRTC接続は一時的な失敗なら3回まで再試行します。

## 走行中の動作

| 状況 | 動作 | 画面・音声（日本語） |
|---|---|---|
| 案内開始 | Nav2のgoalを送信 | 目的地への案内を開始します。 |
| 進行方向が変わった（1秒続いたら） | ― | 直進します。／左に曲がります。／右に曲がります。／まもなく目的地に到着します。 |
| 前方の通路に人（機体の前端から0.65 m以内）※`person_stop: true`の場合 | 停止（Nav2のgoalは残す） | 前方に人がいるため、一時停止します。 |
| 人がいなくなった（1.5秒） | 再開 | 前方が空きました。案内を再開します。 |
| カメラ・YOLOの検出が途切れた | 停止（5秒を超えたら中止） | 画面のみ：カメラの映像を確認しています |
| 障害物（人を含む）が機体の前端から0.8 m以内（LiDAR） | 前進速度を半分に | 障害物が近いため、ゆっくり進みます。 |
| Nav2が迂回 | 迂回経路を走行 | 前方に障害物があります。迂回します。 |
| 到着 | 停止 | 目的地に到着しました。 |
| 到着できない・中止 | 停止 | 目的地に到着できなかったため、案内を中止します。 |

- `perception.yaml`の`obstacle_arbiter`は`person_stop: true`（人の前で停止）です。`false`にすると人でも停止せず、カメラ（YOLO）は動きに使いません（RVizの表示のみ）。減速はLiDARの前方距離、回避はNav2（`/scan`）だけで行います。
- 走行速度はCLIでは指定しません。前進0.6 m/s・旋回1.5 rad/s（旋回はGO2のリモコン操作時の速さ）で、`go2_mat_navigation/motion_guard.py`の`MAX_LINEAR_MPS`・`MAX_YAW_RAD_S`です。Nav2の巡航速度に使い、GO2移動変換は上限で切りません。GO2は約0.2 m/s未満の前進指令では歩き出さない（実機で0.12〜0.14 m/sが30秒間ほぼ前進せず）ため、GO2移動変換は0.05〜0.2 m/sの前進指令を0.2 m/sに持ち上げます。0.5 m/sを超えると障害物の手前の減速・停止が間に合わない場合があります。
- 遅いその場旋回（実機で0.147 rad/sが14秒間回らず）はGO2移動変換が0.3 rad/sに持ち上げます（推定値。ログの「実測 旋回」で確認して`motion_guard.py`の`MIN_TURN_RAD_S`を調整）。
- 到着は位置（0.15 m以内）だけで判定し、向きは見ません。ゴールの向きは経路の最後の進行方向にするので、到着後に向きを合わせる旋回をしません。
- 走行には制限時間がありません。進まない場合はNav2の進捗判定（30秒）と再試行の後に「到着できなかった」で終わります。
- GO2移動変換は走行中、1秒ごとにNav2の指令・GO2へ送った速度・実測の移動/旋回の速さ（位置・向きの変化から計算）・止めた理由をログ（`logs/go2_velocity_bridge.py_*.log`）に残します。
- 人の判定はYOLO（person）、減速の判定はLiDARの前方距離と迂回地点です（`go2_perception/config/perception.yaml`の
  `obstacle_arbiter`：`slow_distance`、`slow_scale`など）。
- カメラ・YOLOの検出が途切れたら、その場で停止して再開を待ちます（画面は「カメラの映像を確認しています」）。
  5秒を超えて途切れた場合、または人の停止判定・音声プログラム自体が止まった場合は、安全のため走行を中止します。
- カメラ映像はGStreamer側で640x360・10fpsに落としてから配信します（2コアのVMで検出が途切れないように。
  `perception.yaml`の`gst_camera`：`output_width`・`output_height`、0で元の1280x720）。
- 人の通過待ちの間も、Nav2の進捗判定は30秒まで待ちます。
- 経路は最初に1回計算し、costmapの障害物で塞がれたときだけ計算し直します（毎秒の再計算では経路が左右に入れ替わり、
  機体が向きを変え続けました。2026-12-16実機）。経路が無い・進めない場合はcostmapを消して3秒待ち、走行全体で30回まで
  やり直します（`go2_mat_navigation/config/navigate_mat.xml`）。
- Nav2のcostmapに入れるLiDARの障害物は4 m以内だけです（`start_nav2.py`の`OBSTACLE_RANGE_M`）。
- 障害物まわりの調整は環境変数でできます（`scripts/go2_local.env`に書くか、コマンドの前に付ける）。

  | 環境変数 | 既定 | 内容 |
  |---|---|---|
  | `GO2_NAV_LIVE_OBSTACLES` | `1` | `0`にするとLiDARの障害物をNav2のcostmapに入れません。Nav2は地図どおりに進み、**障害物を避けません**（人の前で止まる動作は残ります）。迂回でその場旋回が続く場合の切り分け用 |
  | `GO2_SCAN_MIN_HEIGHT` | `-0.26` | 障害物とみなす高さの下限[m]（base_link基準）。床の点が障害物になる場合は`-0.20`などへ上げる |
  | `GO2_SCAN_RANGE_MIN` | `0.15` | base_linkからこれより近い点を使わない[m]。機体自身やケーブルの点が障害物になる場合は`0.45`などへ上げる |

- 障害物の誤検出の確かめ方：`logs/go2_velocity_bridge.py_*.log`の「入力: 正常」「走行開始」と走行中の各行に、
  スキャンで最も近い点（`近い点 全周=距離(向き) 正面=距離(向き)`）と機体の位置・向きが出ます。周りに何も無いのに
  近い点（例：0.4 m前後が同じ向きに出続ける）があれば、機体自身・ケーブル・床の点です。
  `logs/perception_*.log`の「判断：停止=… 減速=…」には、停止・減速が切り替わったときの人・LiDAR・迂回地点の距離が出ます。

## 仕組み

```text
ros2 run go2_guide guide D10 F03
  └─ mat_navigate.py --initial-mat D10 --goal F03 --live --with-perception --rviz --voice go2
       ├─ start_mat_navigation.py   LiDAR TF・/scan・odom TF・初期位置・Nav2（進捗判定30秒）
       ├─ go2_velocity_bridge.py    /cmd_vel → Go2。/navigation/holdで停止、/navigation/speed_scaleで減速
       ├─ ros2 launch go2_perception go2_field.launch.py
       │    lidar_proximity・turn_guide・gst_camera・object_detector・obstacle_arbiter・guide_hud・avoid_switch・rviz2
       └─ python -m integration.guide_voice run --sink go2   /navigation/announcementを再生（WebRTC 1接続）
```

| Topic | 型 | 内容 |
|---|---|---|
| `/navigation/hold` | std_msgs/Bool | trueの間は停止（人の通過待ち） |
| `/navigation/speed_scale` | std_msgs/Float32 | 前進速度の倍率（1.0=通常、減速中0.5） |
| `/navigation/announcement` | std_msgs/String（JSON） | 読み上げる案内 `{key, text, priority, stamp}` |
| `/navigation/guide_text` | std_msgs/String（JSON） | 画面の見出し・補足（latched） |
| `/navigation/guide_hud` | sensor_msgs/Image | RVizで見る案内バナー |
| `/navigation/voice_status` | std_msgs/String（JSON） | 音声プログラムの準備・再生状態 |

各プロセスの記録は`go2_mat_navigation/logs/`にあります。
