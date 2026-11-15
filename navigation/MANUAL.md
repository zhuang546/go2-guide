# 実行・実機データ収集マニュアル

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
