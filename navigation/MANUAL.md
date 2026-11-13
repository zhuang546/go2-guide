# 操作マニュアル（障害物担当：ビルド・テスト・シミュレーション）

障害物担当のパッケージを、**上から順にコマンドを実行するだけ**でビルド・テスト・シミュレーションできるようにまとめた手順書です。
設計の説明は[README.md](README.md)、テスト内容の詳細は[TESTING.md](TESTING.md)を参照してください。

| パッケージ | 役割 |
|---|---|
| `go2_perception` | 本体：物体通知（YOLO＋LiDAR）、進行方向表示、点群地図の変換 |
| `go2_obstacle_detection_sim` | **テスト・デモ専用**：架空の教室と仮想ロボットによるシミュレーター（実機では使用しない） |

## 0. 前提

- Ubuntu 22.04、ROS 2 Humble（`ros-humble-desktop`）がインストール済み
- このリポジトリをクローン済み
- 以下の`~/hackaton_proj/go2-guide`はクローン先の例です。各自のクローン先に読み替えてください。
- 仮想マシン（Parallelsなど）では、ログイン画面で「Ubuntu on Xorg」を選ぶと、RVizの表示や画面録画が安定します（`echo $XDG_SESSION_TYPE`が`x11`ならOK）。

## 1. 初回だけ行うセットアップ

```bash
# 1-1. ROS 2を読み込む
source /opt/ros/humble/setup.bash

# 1-2. aptの依存（Nav2、RVizなど）を入れる
cd ~/hackaton_proj/go2-guide/navigation/ros2_ws
sudo rosdep init        # 既に初期化済みならエラーになるが問題ない
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro humble -y

# 1-3. uvがなければ入れる（入れた後、端末を開き直すかPATHを読み込み直す）
command -v uv || curl -LsSf https://astral.sh/uv/install.sh | sh

# 1-4. pipの依存（ultralytics、numpy<2）をuvの仮想環境に入れる
cd ~/hackaton_proj/go2-guide/navigation
uv venv --python /usr/bin/python3 --system-site-packages .venv
source .venv/bin/activate
uv pip install -r requirements.txt

# 1-5. ビルドする（必ず仮想環境のPythonで実行する）
cd ros2_ws
python -m colcon build --symlink-install --packages-select go2_perception go2_obstacle_detection_sim
source install/setup.bash

# 1-6. 確認：実行ファイルが仮想環境のPythonを使っていること
head -1 install/go2_perception/lib/go2_perception/object_detector
#   → .venv/bin/python で終わるパスが表示されればOK
```

仮想環境とROSを組み合わせる理由（`--python /usr/bin/python3`、`--system-site-packages`、`python -m colcon`）は[README.md](README.md)の「セットアップ」を参照してください。

## 2. 新しい端末を開くたびに行うこと

```bash
source /opt/ros/humble/setup.bash
source ~/hackaton_proj/go2-guide/navigation/.venv/bin/activate
source ~/hackaton_proj/go2-guide/navigation/ros2_ws/install/setup.bash
```

以降の手順は、この3行を実行した端末で行います。

## 3. 単体テスト

```bash
cd ~/hackaton_proj/go2-guide/navigation/ros2_ws
python -m colcon test --packages-select go2_perception go2_obstacle_detection_sim \
  --event-handlers console_direct+
colcon test-result --verbose
```

期待される結果：`Summary: 28 tests, 0 errors, 0 failures, 0 skipped`
（go2_perceptionが21件、go2_obstacle_detection_simが7件）

## 4. シミュレーション（RVizで動きを見る）

端末を3つ使います。それぞれで先に「2.」の3行を実行してください。

```bash
# 端末1：地図の生成、仮想ロボット、Nav2、turn_guide、RVizをまとめて起動
ros2 launch go2_obstacle_detection_sim sim.launch.py
```

```bash
# 端末2：RVizに教室の地図が表示されてから、目的地をNav2へ送る
ros2 run go2_obstacle_detection_sim send_test_goal
```

```bash
# 端末3（任意）：進行方向のTopicを見る
ros2 topic echo /navigation/turn_direction
```

確認の流れ：

1. 端末2を実行すると経路が表示され、ロボットが通路を右へ進む。端末1に`現在：直進`。
2. 進んでいる間に、RVizの「Publish Point」を押してロボットの前方の通路（例：x=4.1, y=3.0付近）をクリックする。
   赤い椅子が現れ、経路が迂回するものに変わり、端末1に`現在：左折`または`現在：右折`。
3. 目的地に近づくと`現在：まもなく到着`、端末2に`目的地に到着しました`。
4. 終了するときは、各端末で`Ctrl+C`。

詳しい確認項目・表示の意味は[TESTING.md](TESTING.md)の3〜5章を参照してください。

## 5. コードを変更した後

```bash
cd ~/hackaton_proj/go2-guide/navigation/ros2_ws
python -m colcon build --symlink-install --packages-select go2_perception go2_obstacle_detection_sim
source install/setup.bash
python -m colcon test --packages-select go2_perception go2_obstacle_detection_sim \
  --event-handlers console_direct+
colcon test-result --verbose
```

## 6. 実機での実行（参考・未検証）

Go2実機での動作はまだ確認していません。実行にはカメラ画像のアダプター、TF（センサーの取付位置）、経路担当のNav2の設定が必要です（[README.md](README.md)の「前提」参照）。

```bash
# 物体通知と進行方向表示
ros2 launch go2_perception perception.launch.py \
  cloud_topic:=/utlidar/cloud image_topic:=/camera/image_raw \
  camera_info_topic:=/camera/camera_info plan_topic:=/plan

# 教室をスキャンした点群（PCD）からNav2用の地図を作る
ros2 run go2_perception build_map ~/maps/classroom.pcd ~/maps/classroom --floor-z 0.0
```

## 7. うまくいかないとき

| 症状 | 対処 |
|---|---|
| `Package '...' not found` | 「2.」の3行を実行したか確認する |
| `colcon test-result`が`0 tests` | 「5.」のとおりビルドし直してからテストする |
| RVizの表示部分が真っ黒 | もう一度起動する。直らなければ`export OGRE_RTT_MODE=Copy`、それでも駄目なら`export LIBGL_ALWAYS_SOFTWARE=1`（遅くなる）を設定してから起動する |
| ロボットが動かない | `ros2 topic echo /cmd_vel`で速度指令が出ているか、端末1にNav2のエラーがないか確認する |
| `ros2 run`で`ModuleNotFoundError: ultralytics` | 「1-5」のとおり`python -m colcon build`でビルドし直す |
