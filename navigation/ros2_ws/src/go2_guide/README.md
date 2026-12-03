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
bash scripts/run_guide.sh D10 F03 --speed 0.15     # 環境の読み込み・必要ならビルド・起動を1コマンドで
```

`run_guide.sh`の引数はそのまま`ros2 run go2_guide guide`に渡ります。同じ端末で続けて使う場合：

```bash
source scripts/env_go2.sh                          # venv・ROS・unitree_ros2・Cyclone DDSのNIC・ワークスペース
go2_build_if_needed                                # ソースを変えたとき（未ビルド・古い場合だけビルド）

ros2 run go2_guide guide D10 F03                  # D10の中心・図の右向き(0度)から出発しF03へ
ros2 run go2_guide guide D10 F03 --speed 0.15     # 前進速度の上限[m/s]（省略時0.23、0.05〜0.5）
ros2 run go2_guide guide D10 F03 --start-yaw 90   # 出発時の向き（0=図の右、90=図の上、180=図の左）
ros2 run go2_guide guide D10 F03 --plan-only      # 経路計算・表示だけ（機体は動かない）
```

- 実行前にGo2の基準点を出発マットの中心に置き、`--start-yaw`の向きで停止させます（この方式はAMCLを使わず、
  指定した初期位置を基準にオドメトリを地図へ変換します）。
- 既存のNav2・SLAM・Scan/TF・WebRTC音声プログラム・スマホアプリは終了しておきます。
- 終了はCtrl+C（Nav2の取消とGo2の停止の後、全プロセスを終了）。リモコンで停止できる人を必ず配置します。
- 主なオプション：`--voice go2|local|none`、`--no-rviz`、`--camera gst|sdk2|none`、`--network-interface`、
  `--keep-builtin-avoid`、`--use-existing-inputs`、`--dry-run`（実行するコマンドの表示だけ）。

## 初回だけの準備（scripts/setup_once.shが行う内容）

- aptパッケージ（Nav2・pointcloud_to_laserscan・Cyclone DDS・GStreamer・ffmpeg・Noto CJKフォント等）
- `~/unitree_ros2`の取得とビルド（場所は`scripts/go2_local.env`の`UNITREE_ROS2_DIR`で変更可）
- `navigation/.venv`（`--system-site-packages`）と`navigation/requirements.txt`・`interaction/go2_voice/requirements.txt`
- `scripts/go2_local.env`（NIC名）と`interaction/go2_voice/.env`（Go2接続・OpenRouterのキー）の作成と確認
- `yolo11n.pt`の取得、`go2_perception`・`go2_guide`のビルド、日本語の案内音声の作成

案内音声を手動で作る場合（OpenRouterのキーを`interaction/go2_voice/.env`に、ffmpegが必要）：

```bash
ros2 run go2_guide guide_voice prepare
ros2 run go2_guide guide_voice check
```

画面の日本語にはNoto CJKフォントを使います（ない場合は英語で表示：`sudo apt install fonts-noto-cjk`）。
音声の文言は`go2_perception/announcer.py`の`PHRASES`です。変更したら`prepare`をやり直します。

## 走行中の動作

| 状況 | 動作 | 画面・音声（日本語） |
|---|---|---|
| 案内開始 | Nav2のgoalを送信 | 目的地への案内を開始します。 |
| 進行方向が変わった（1秒続いたら） | ― | 直進します。／左に曲がります。／右に曲がります。／まもなく目的地に到着します。 |
| 前方の通路に人 | 停止（Nav2のgoalは残す） | 前方に人がいるため、一時停止します。 |
| 人がいなくなった（1.5秒） | 再開 | 前方が空きました。案内を再開します。 |
| 人以外の障害物が1.2 m以内 | 前進速度を半分に | 障害物が近いため、ゆっくり進みます。 |
| Nav2が迂回 | 迂回経路を走行 | 前方に障害物があります。迂回します。 |
| 到着 | 停止 | 目的地に到着しました。 |
| 到着できない・中止 | 停止 | 目的地に到着できなかったため、案内を中止します。 |

- 人の判定はYOLO（person）、減速の判定はLiDARの前方距離と迂回地点です（`go2_perception/config/perception.yaml`の
  `obstacle_arbiter`：`slow_distance`、`slow_scale`など）。
- カメラ・YOLOの停止判定、または音声プログラムが止まった場合は、安全のため走行を中止します。
- 人の通過待ちの間は走行の制限時間を進めず、Nav2の進捗判定も30秒まで待ちます。

## 仕組み

```text
ros2 run go2_guide guide D10 F03 --speed 0.2
  └─ mat_navigate.py --initial-mat D10 --goal F03 --live --max-speed 0.2 --with-perception --rviz --voice go2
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
