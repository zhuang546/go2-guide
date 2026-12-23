# 実行・実機データ収集マニュアル

## 0. カメラ・YOLO表示・人の前での停止デモ

### 0-1. 最初の実機接続で一度だけ：カメラ検査

有線LAN接続（`bash scripts/go2_connect_parallels.sh`）の後、リポジトリのルートで実行します。
移動指令や設定変更は送りません（内蔵障害物回避は状態を読むだけです）。約1分で終わります。

```bash
# GStreamer検査に必要なaptパッケージ（未導入なら一度だけ）
sudo apt install gstreamer1.0-tools gstreamer1.0-plugins-good gstreamer1.0-plugins-bad \
  gstreamer1.0-libav python3-gi gir1.2-gst-plugins-base-1.0
bash navigation/scripts/probe_go2_camera.sh --nic enx00e04c6803d9
# WebRTC映像も試す場合（interaction/go2_voice/.envが必要。スマホアプリ等のWebRTC接続は切る）
bash navigation/scripts/probe_go2_camera.sh --nic enx00e04c6803d9 --webrtc
```

最後に表示される`推奨設定`と`navigation/bags/camera_probe_*.tar.gz`を確認します。
推奨がGo2FrontVideoData/SDK別プロセス/WebRTCの場合は追加実装が必要なので、`.tar.gz`を開発担当へ渡します。
同じ結果にVMでのYOLO速度（imgsz 640/480/320）も入るので、遅ければ`perception.yaml`の`image_size`を下げます。

### 0-2. 映像とYOLOだけを確認（Nav2なし）

```bash
source /opt/ros/humble/setup.bash && source ~/unitree_ros2/setup.sh
source navigation/.venv/bin/activate && source navigation/ros2_ws/install/setup.bash
ros2 launch go2_perception go2_field.launch.py enable_detector:=true person_stop:=true camera:=gst \
  network_interface:=enx00e04c6803d9 rviz:=true
```

RVizのDetectionImageに枠とラベル（person、chair、dining tableなど英語）が出れば成功です。
`camera:=gst`は検査の推奨に合わせて`sdk2`や`none image_topic:=/xxx`に変えます。
`ros2 topic echo /navigation/obstacle_guard`で、前に立つとholdがtrueになることを確認できます。

### 0-3. 目的地案内と組み合わせる

```bash
bash navigation/scripts/test_go2_navigation.sh --goal C03 --enable-detector \
  --camera gst --network-interface enx00e04c6803d9 --rviz
```

`--live --enable-detector`（実機を動かし、人の前での停止判定もある場合）だけ、起動中はGo2内蔵の障害物回避を
無効にし、終了時に元へ戻します（`--keep-builtin-avoid`で無効化しません）。経路計画のみや検出なしの起動では変更しません。
通信断・強制終了などで戻らなかった場合は、次の手順で手動で有効に戻します（先に`echo`を起動）。

```bash
ros2 topic echo /api/obstacles_avoid/response &
ros2 topic pub --once /api/obstacles_avoid/request unitree_api/msg/Request \
  "{header: {identity: {id: 1, api_id: 1001}}, parameter: '{\"enable\": true}'}"
ros2 topic pub --once /api/obstacles_avoid/request unitree_api/msg/Request \
  "{header: {identity: {id: 2, api_id: 1002}}, parameter: '{}'}"   # data: '{"enable":true}'なら復帰済み
```

`--enable-detector`では停止判定（`/navigation/obstacle_guard`）が
OKでない間は目的地を受け付けず、移動中なら取り消します。人の前ではholdでGo2が止まり、
Nav2のgoalは残るので、人がいなくなれば続きから進みます（30秒を超えるとNav2がgoalを失敗にします）。
実機を動かすときは従来どおり`--live --map-verified`を追加します。

案内の読み上げは別の端末で起動します（手順は[integration/README.md](../integration/README.md)）。

```bash
bash integration/run_obstacle_voice.sh run --lang ja
```

## 目的地・障害物通知の統合実機テスト

`test_go2_navigation.sh`は目的地担当の`navigate.py`と障害物担当の
`go2_field.launch.py`を同時に起動します。単独起動は従来どおり使えます。
初回とlaunch変更後には、先にROS環境とvenvを読み込んでビルドします。

```bash
cd ~/hackaton_proj/go2-guide
source /opt/ros/humble/setup.bash
source navigation/.venv/bin/activate
cd navigation/ros2_ws
python -m colcon build --symlink-install --packages-select go2_perception
cd ../..
bash navigation/scripts/test_go2_navigation.sh --check
```

`--check`はROS graphの確認だけで、補助ノードや駆動を起動しません。
既存Nav2、同じ地図の`/map`、新鮮な`map→odom→base_link`、LiDAR TF、`/scan`が
準備済みなら、次のコマンドで現在位置から計画し、近接・方向通知を同じ端末で確認します。

```bash
bash navigation/scripts/test_go2_navigation.sh --goal C03
```

既定ではLiDAR近接と方向・運動通知だけを起動し、実機への移動目標は送りません。
経路計画だけの場合、NavigateToPoseが動かないので方向は`NO_PATH`のままでも正常です。
`--goal`を省略すると既存の対話入力（目的地、停止、終了）を使えます。
cloudは`/utlidar/cloud`、odomは`/utlidar/robot_odom`、cmdは`/cmd_vel`、
stateは`/sportmodestate`です。`--cloud-topic`、`--odom-topic`、`--cmd-topic`、
`--state-topic`で上書きし、同じ値を両プログラムに渡します。

Nav2やLaserScanがない場合だけ、既存の起動ツールも同じプロセス管理に含められます。
`--start-scan`には`ros-humble-pointcloud-to-laserscan`が必要です。必要なROSパッケージの
導入は目的地担当のREADME_ja.txtを参照してください（この入口は自動インストールしません）。
`--publish-lidar-tf`は既存のLiDAR TFがない場合だけ指定します。
次の高さは2026-11-18の機体の例であり、床と機体の高さを現場で確認してください。

```bash
bash navigation/scripts/test_go2_navigation.sh --goal C03 \
  --start-nav2 --start-scan --scan-min-height -0.26 --scan-max-height 0.60 \
  --publish-lidar-tf --ready-timeout 90
```

この起動でもodomの動的TFは自動生成しません。`/odom`と`odom→base_link`がない場合は、
目的地担当のREADME_ja.txtの手順で`sport_odometry.py`を用意し、
確認済みの`--velocity-frame`を指定したうえで`--odom-topic /odom`を使ってください。
Nav2を新しく起動した場合はRVizの2D Pose Estimateで初期位置を与えます。
同梱の地図と現場の座標が一致することを確認した後に実機を動かす場合は、
上の実際の構成に`--live --map-verified`を追加します。既存Nav2を使う例：

```bash
bash navigation/scripts/test_go2_navigation.sh --goal C03 --live --map-verified
```

従来の速度・地図・TF・Scan・bridgeの確認に加え、近接通知が新鮮な`OK`になるまで待ちます。
移動中に通知がSTALE/TF_UNAVAILABLEになったり途切れたりすると、既存の取消処理を呼びます。
ROS Topic経由の目的地指示にも同じ確認を適用します。近接通知は監視用であり、実際の回避は
Nav2のcostmap/controllerが行います。Go2のheaderとPC時刻の差は補正せず、
Nav2/TF/Scanに必要な時刻同期が未解決なら実機移動は準備完了になりません。

校正済みカメラ画像・CameraInfo・カメラTF・点群との時刻同期を用意した場合だけ、
`--enable-detector`を追加するとYOLOの`obstacle_event`も表示します。
`--image-topic`、`--camera-info-topic`、raw画像用の`--calibration-file`、
補正済み画像用の`--image-is-rectified`を指定できます。カメラドライバーは自動起動しません。

同じperceptionやScanの重複起動を検出すると終了します。管理下の補助プロセスが落ちた場合も
目的地の取消を試み、終了時は取消後に補助プロセスを停止します。
補助プロセスの詳細ログは`ros2_ws/src/go2_destination_navigation/logs/`、ROSログは
`navigation/bags/ros_logs/`です。どちらもローカル専用でGitから除外します。

実機を使わない統合テストは、上のROS/venv/ビルド環境を読み込んだ端末で実行できます。
テスト専用Topicとlocalhostの別ドメインを使い、Go2駆動指令は送りません。

```bash
source navigation/ros2_ws/install/setup.bash
ROS_DOMAIN_ID=178 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  PYTHONPATH="$PWD/navigation/ros2_ws/src/go2_destination_navigation:${PYTHONPATH:-}" \
  python -m pytest -q navigation/ros2_ws/src/go2_destination_navigation/test_integration*.py
```

## 1. 実機の前に一度だけ準備する

授業と同じUbuntu外部PCを使います。Go2とは有線LANで接続します。
Parallelsの場合、Ubuntu guest側の接続が必要です。収集スクリプトはネットワーク設定を書き換えません。

```bash
cd ~/hackaton_proj/go2-guide
source /opt/ros/humble/setup.bash
source navigation/.venv/bin/activate
cd navigation/ros2_ws
rosdep check --from-paths src --ignore-src
python -m colcon build --symlink-install --packages-select go2_perception go2_obstacle_detection_sim
source install/setup.bash
```

初期の依存導入はREADMEの手順を使います。収集スクリプトはパッケージを自動インストールしません。
実機PCには授業の`unitree_ros2`（`unitree_go`/`unitree_api`）を準備します。
`~/unitree_ros2/setup.sh`が存在すれば、入口スクリプトが自動で読み込みます。
別の場所なら、授業で使った環境を一度sourceしてから実行してください。

収集はソースから起動するため、収集ツールだけならcolconの再ビルドは不要です。
カメラのROS Topicがなければ、インストール済みSDKとCycloneDDS設定のNICを使って
読み取り専用カメラブリッジを自動起動します。SDK/NICが見つからなければ理由を保存して他の収集を続けます。
SDK導入は[公式手順](https://github.com/unitreerobotics/unitree_sdk2_python#installation)に従い、授業前に行います。
SDKは任意依存で、既存のROSカメラがあれば不要です。
今回の収集ではsensor_msgs/Imageが見つからず、SDK経由の画像も未取得です（2026-11-18）。
ただし2026-11-18はSDK導入後も、`camera_sdk.log`に`DDS_RETCODE_BAD_PARAMETER`が出て画像を取得できませんでした。
同じログが出たら、次の2つを比べて原因を切り分けます（venvを有効にし、`~/unitree_ros2/setup.sh`をsourceした端末で実行）。

```bash
NIC=enx00e04c6803d9   # ジョンのUSB-LANアダプタ（Realtek RTL8153）。別のアダプタならip -br linkの名前に置き換える
# A: SDKだけ。codeが0で/tmp/go2_front.jpgが開ければSDKとネットワークは正常
python -c "from unitree_sdk2py.core.channel import ChannelFactoryInitialize as F; from unitree_sdk2py.go2.video.video_client import VideoClient as V; F(0,'$NIC'); c=V(); c.SetTimeout(3.0); c.Init(); code,d=c.GetImageSample(); print('code',code,len(d)); open('/tmp/go2_front.jpg','wb').write(bytes(d))"
# B: 先にrclpyのノードを作る。AだけがOKなら、ROSとSDKの同一プロセス利用が原因候補
python -c "import rclpy; rclpy.init(); n=rclpy.create_node('t'); from unitree_sdk2py.core.channel import ChannelFactoryInitialize as F; from unitree_sdk2py.go2.video.video_client import VideoClient as V; F(0,'$NIC'); V(); print('OK')"
```

Aも失敗する場合は、`env -u CYCLONEDDS_URI python -c "…Aと同じ…"`でCycloneDDS設定の影響も確認します。


### 有線LANの接続確認（2026-11-18の実機で確認した手順）

- Parallelsでは、USB-LANアダプタを差したときの選択で「Parallels（Ubuntu）」側に接続します。Ubuntuに`enx…`という名前のNICが現れます。
- PC側のNICにGo2と同じサブネットの固定IPを付けます（例：`192.168.123.222/24`）。Go2本体は`192.168.123.161`です。自分のIPへのpingは接続確認になりません。
- 公式`unitree_ros2`の`setup.sh`は`/opt/ros/foxy`とNIC`enp3s0`が固定されています。Humbleでは両方を書き換えます。
  書き換えないと、入口スクリプトが自動で読み込んだときに停止するか、別のNICを使います。
- NIC名は`enx`＋USB-LANアダプタのMACアドレスです。同じアダプタならPCを変えても同じ名前で、アダプタを替えると変わります。
  2026-11-18のアダプタ(TA's adapter)は`enx9c69d36cc027`、ジョンのアダプタ（Realtek RTL8153、MAC `00:e0:4c:68:03:d9`）は`enx00e04c6803d9`です。

```bash
NIC=enx00e04c6803d9   # ジョンのUSB-LANアダプタ。別のアダプタならip -br linkで確認した名前に置き換える
sudo ip link set $NIC up
sudo ip addr add 192.168.123.222/24 dev $NIC
ping -c 3 192.168.123.161
sudo apt install ros-humble-rmw-cyclonedds-cpp ros-humble-rosidl-generator-dds-idl libyaml-cpp-dev
git clone https://github.com/unitreerobotics/unitree_ros2 ~/unitree_ros2
(source /opt/ros/humble/setup.bash && cd ~/unitree_ros2/cyclonedds_ws && colcon build)   # venvを有効にしていない端末で
sed -i "s#/opt/ros/foxy#/opt/ros/humble#; s#NetworkInterface name=\"[^\"]*\"#NetworkInterface name=\"$NIC\"#" ~/unitree_ros2/setup.sh
source ~/unitree_ros2/setup.sh && ros2 daemon stop
ros2 topic echo /sportmodestate --once
```

Apple SiliconのParallels（aarch64）では、SDKが要求する`cyclonedds==0.10.2`にLinux aarch64用のwheelがありません。
SDKのREADMEの手順でCyclone DDS 0.10.xをビルドし、`CYCLONEDDS_HOME`を設定してからvenvに導入します。

## 2. 現場ではこのコマンドを実行する

```bash
cd ~/hackaton_proj/go2-guide
bash navigation/scripts/collect_go2_session.sh
```

60秒で自動終了します。Topic名・値・QoSを人が読み取る必要はありません。
別の端末でechoやparam dumpを実行する必要もありません。
結果は`navigation/bags/survey_<UTC時刻>/`と同名の`.tar.gz`へ保存されます。
最後に表示された`.tar.gz`をそのまま渡してください。`bags/`は既存の.gitignoreで除外されます。

収集内容:

- Image/CompressedImage、CameraInfo、点群、TF、Odometry、経路、costmap、IMU。
- 授業の`/sportmodestate`、`/api/sport/request`など、対応する型のTopic。
- Nav2 Action status/feedback、BTログ、起動中のperceptionの出力。
- nodeのパラメーター（非同期取得）、Topic一覧、メッセージ定義、publisher/QoS。
- 受信数・時刻、画像PNG、点群NPZ、TF関係、環境情報、使用したソースのコピーとハッシュ。
- 欠落・型の読込失敗・応答なし。データがない場合も失敗理由と取得済み資料を保存。

スクリプトは移動指令を送信しません。教材のdemo_script.py/keyboard_velocity.pyも自動実行しません。
授業資料の「複数プログラムから同時に動作指令を送らない」という条件を保ちます。
収集のために立つ・歩く必要がある場合は、授業で使う既存の操作担当が操作します。
Nav2が未起動でもセンサーとネイティブ状態の収集は可能です。

## 3. 一度の訪問で追加すると有用な三つの記録

値を画面で確認する作業はありません。必要なのは物体・ボードの配置と実測値の入力だけです。
すべて同じスクリプトを使い、それぞれ別の圧縮ファイルになります。

### 距離: 物体を固定し、実測値だけを指定する

Go2を通常の立位で停止させ、同じlabelの物体が一つだけ見えるようにします。
基準距離はbase_frame原点を床へ投影した点から、物体の近い観測表面までの水平距離です。
原点が分からなければ、写真と「どこから測ったか」を`--notes`に残してください。
原点を推測して正確な距離と見なさないでください。

```bash
bash navigation/scripts/collect_go2_session.sh --mode distance --duration 20 \
  --truth-distance 1.5 --label chair --bearing 0 \
  --notes '通常の立位。基準点と対象物の配置は写真を参照。'
```

1.5は例です。巻尺で測った実際のm値を入力します。
可能なら1.0m/1.5m/2.0m/2.5m、次に左右配置を条件ごとに記録します。
撮影中はロボットと対象を固定します。距離はセンサーだけから真値を自動生成できません。
YOLOが動いていなくても原始データと基準値が残るため、後から距離誤差を計算できます。
`distance`モード自体はYOLOを起動せず、精度合格とも判定しません。

### 校正: ボードを写すだけで保存する

カメラの正しい校正YAMLが提供されていれば、ファイルを結果フォルダーに追加してください。
ない場合は、内部交差点8×6・一辺25mmの平らなチェスボードを用意します。
実際のボード寸法に合わせて引数を変えます。

```bash
bash navigation/scripts/collect_go2_session.sh --mode calibration --duration 90 \
  --board 8x6 --square 0.025
```

ボードを画面の中央・上下左右・近距離/遠距離・傾斜付きでゆっくり提示し、各位置で止めます。
画像は約0.5秒ごとに保存され、元の画像とCameraInfoはbagにも残ります。
ここでは校正の計算や合否判定をせず、後で処理する資料を収集します。
カメラが配信されていなければ画像は得られません。その場合も失敗ログを保存します。

### 運動状態: 収集中に既存の操作方法で動かす

```bash
bash navigation/scripts/collect_go2_session.sh --mode motion --duration 60
```

担当者が授業の操作方法で「停止→前進→停止→左旋回→右旋回→後退→停止」を低速で行います。
収集プログラムからこれらの動作を指示することはありません。
Nav2が使える場合は目標設定・取消・到着・障害物追加も収集できます。
Nav2がなければAction関連が欠けるだけで、sportmodestateによる運動解析は可能です。

## 4. 手入力が必要な情報を一つのファイルにまとめる

センサー取付位置や床からの基準点高さは、資料にもTopicにもない場合、自動確定できません。
取得できる場合だけ次のYAMLを作り、各実行に`--measurements /absolute/path/measurements.yaml`を付けます。
不明値はnullのままにします。写真・提供されたURDF/calibration YAMLも同じ結果フォルダーへ入れてください。
圧縮後にファイルを追加した場合は、追加したフォルダー全体を渡してください。

```yaml
base_frame: base_link
base_height_m: null
camera_mount_xyz_rpy: null
lidar_mount_xyz_rpy: null
notes: '基準点の写真、正常立位、カメラ/LiDARの型番など'
```

基準点の高さをh、除外したい床上高さを0.10mとした例では`min_z=-h+0.10`です。
これは設定を確定する式ではなく、実測と点群を照合する出発点です。
Nav2 costmapの高さ基準は別なので、この値をそのまま流用しません。

## 5. 渡すものと、後から行う作業

各コマンドが出力した`.tar.gz`を全部渡してください。値の抜き書きや再実行は不要です。
追加の写真/YAMLがあればフォルダー全体をまとめて渡せば十分です。

| ファイル/フォルダー | 後で確認する内容 |
|---|---|
| report.json / SUMMARY.md | 何が届いたか、欠落と失敗理由 |
| bag/ | 元メッセージ・時刻・動的状態を再解析 |
| samples/ / schemas/ | 実機の型・frame・校正情報 |
| interfaces/ / software_versions.json | メッセージ定義の原本とPythonライブラリーの版 |
| parameters/ / tf_frames.yaml | 設定・座標関係 |
| images/ / *_raw.npz / *_base.npz | 映像と点群の対応・床・身体フィルター |
| field_notes.yaml | 真値・配置・手動測定 |
| program_snapshot/ / source_checksums.json | その日に実行した版を識別 |

収集成功はTF・校正・距離精度の正しさを意味しません。
物理測定値なしでセンサーの取付位置や絶対誤差を保証することはできません。
受信できなかった画像や、撮っていないチェスボードを後から復元することもできません。
そのような未取得項目も結果ファイルから判断します。

## 6. 通常のperception実行と出力

```bash
source navigation/ros2_ws/install/setup.bash
ros2 launch go2_perception perception.launch.py
```

標準raw画像はCameraInfo K/Dで補正します。補正済み画像は
`image_topic:=/camera/image_rect image_is_rectified:=true`を指定します。
未校正で記録したraw画像は、後で`calibration_file:=/absolute/path/camera.yaml`を指定して再処理できます。

`/navigation/obstacle_event`は物体通知、`/navigation/turn_direction`は計画上の方向です。
`/navigation/navigation_state`は実測運動・Nav2状態・命令意図を分離したJSONです。
実測運動は新鮮な`/odom`を優先し、なければ教材のposition/yaw変化を使います。
後者のsourceは`sportmodestate_pose_delta`で、受信時刻と固定座標のpositionという前提に基づく推定です。
標準odomやmap TFを代わりに生成するものではありません。
`/api/sport/request`のMove/StopMoveは命令意図としてのみ観測します。

ARRIVEDはNav2成功、ARRIVINGは経路の近接案内です。
DETOUR_INFERREDはcostmapと経路変化による推定で、停止原因や全ての局所回避を保証しません。
入出力の詳細は[インターフェース仕様](docs/navigation_interfaces.md)、実機なしの検証は[TESTING.md](TESTING.md)、
教材から確定できた情報は[教材の確認結果](docs/course_evidence.md)を参照してください。

## 7. 次回のLAN接続で実際に検査する（2026-11-18のデータを反映）

### 訪問前: ビルドする

```bash
cd ~/hackaton_proj/go2-guide
source /opt/ros/humble/setup.bash
source navigation/.venv/bin/activate
cd navigation/ros2_ws
python -m colcon build --symlink-install --packages-select go2_perception
source install/setup.bash
```

### カメラなし: 一つのコマンドで検査・記録する

有線LANと授業環境を前回同様に接続した後、リポジトリのルートで実行します。

```bash
bash navigation/scripts/test_go2_field.sh 60
```

60秒間、近接通知と実測運動を起動して結果を自動収集します。
既知のLiDAR変換をstatic TFで発行し、`/utlidar/cloud`と`/utlidar/robot_odom`を使います。
結果の`.tar.gz`には`/navigation/proximity`、`navigation_state`、元の点群、起動ログも入ります。
Nav2やロボットの駆動を起動するコマンドではありません。

この間、まず通常の立位で停止して記録し、その後前方の物体を一つ近づけたり遠ざけたりします。
床から十分高く幅のある箱などから試し、物体の配置・基準点・巻尺距離を写真/メモで残します。
ロボット自体を歩かせる必要はありません。値を読み取らず圧縮ファイルをそのまま渡せます。
物体名や「その物体の正確な距離」の合格判定にはカメラと実測真値が引き続き必要です。

表示を見たいときだけ、別端末で次を実行します。

```bash
source /opt/ros/humble/setup.bash
source navigation/ros2_ws/install/setup.bash
ros2 topic echo /navigation/proximity
```

front.near=trueは前方2m以内に点群の支持があるという意味です。
nullは観測不足、STALEは更新停止です。既存環境にも物体があるため、開始直後からtrueでも異常とは限りません。
今回の2,726スキャンでは2,548スキャンで前方距離を計算できましたが、巻尺真値がなく精度合格は未判定です。

同じ機体で既にLiDAR TFを別の担当が発行している場合は重複を避けます。

```bash
bash navigation/scripts/test_go2_field.sh 60 publish_lidar_tf:=false
```

### 手動起動またはカメラ付きの次段階

```bash
ros2 launch go2_perception go2_field.launch.py
```

カメラ画像・適切なCameraInfo・base_linkからカメラoptical frameへのTFを用意できた後だけ、
次のオプションでYOLOも起動します。

```bash
ros2 launch go2_perception go2_field.launch.py enable_detector:=true \
  image_topic:=/camera/image_raw camera_info_topic:=/camera/camera_info
```

画像・点群headerのクロック差も補正/同期する必要があります。
現在のbagではGo2 headerがPCより0.21〜1.83秒先で、画像とのheader同期や鮮度検査を通らない可能性があります。
LiDAR専用の受信時刻判定はこの問題を隠してYOLOを成功扱いにするものではありません。
カメラのSDK初期化エラーと校正・TFは未解決なので、次回はまずカメラなしの検査を完了させます。

`go2_field.launch.py`はmap→base_linkやodom→base_linkの動的TFを生成しません。
Nav2の移動・回避を検査する段階では、経路/統合担当の地図・localization・時刻同期・速度ブリッジが別途必要です。
Go2内蔵回避が有効だったことだけで、こちらのNav2/YOLOによる回避が動いたとは判断しません。

### 取得済みデータを再解析するCLI

この処理はbagの内容をTopicへ再生せず読み取るだけです。実機への接続は不要です。

```bash
ros2 run go2_perception analyze_recording \
  navigation/bags/survey_20261118T052921782432Z \
  navigation/bags/survey_20261118T053910447595Z \
  navigation/bags/survey_20261118T055221944777Z \
  --output /tmp/go2_field_validation.json
```

対応点からの内部変換、床平面、headerと受信の時刻差、全スキャンの近接通知を再計算します。
根拠の小さいJSONは`docs/field_validation_20261118.json`に保存し、大容量の原本bagはGit除外のまま保管します。
