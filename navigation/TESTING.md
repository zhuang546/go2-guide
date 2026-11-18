# テスト方法（障害物担当：go2_perception）

実機のデータ収集は[MANUAL.md](MANUAL.md)の一括スクリプトを使います。
この文書は開発時のテストとシミュレーターの説明です。

障害物担当のコード（`go2_perception`）を確認する手順です。
確認には、テスト・デモ専用のパッケージ`go2_obstacle_detection_sim`を使います。
コマンドだけを順番に実行したい場合は[MANUAL.md](MANUAL.md)を参照してください。

> **注意**：`go2_obstacle_detection_sim`と架空の教室データ（`test_classroom.yaml`）は**テスト専用**です。
> 実際の教室をスキャンしたデータでも、Go2実機用の設定でもありません。実機では使用しないでください。

| 種類 | 置き場所 | 内容 |
|---|---|---|
| 単体テスト | `ros2_ws/src/go2_perception/test/` | 本体（go2_perception）の計算の確認 |
| 単体テスト | `ros2_ws/src/go2_obstacle_detection_sim/test/` | 架空の教室データと仮想LiDARの確認 |
| 架空の教室データ | `ros2_ws/src/go2_obstacle_detection_sim/worlds/test_classroom.yaml` | 壁・机・椅子・出発地・目的地 |
| シミュレーター | `ros2_ws/src/go2_obstacle_detection_sim/` | 仮想ロボット＋Nav2＋turn_guide＋RViz |

## 0. 準備

[README.md](README.md)の「セットアップ」を済ませた後、2つのパッケージをビルドします。
`rosdep install`で、Nav2・RVizなどシミュレーターに必要なaptパッケージも入ります。
`~/hackaton_proj/go2-guide`はリポジトリのクローン先の例です。各自のクローン先に読み替えてください。

```bash
source /opt/ros/humble/setup.bash
source ~/hackaton_proj/go2-guide/navigation/.venv/bin/activate
cd ~/hackaton_proj/go2-guide/navigation/ros2_ws
rosdep install --from-paths src --ignore-src --rosdistro humble -y
python -m colcon build --symlink-install --packages-select go2_perception go2_obstacle_detection_sim
source install/setup.bash
```

新しい端末を開いたときは、毎回次の3行を実行してから作業します。

```bash
source /opt/ros/humble/setup.bash
source ~/hackaton_proj/go2-guide/navigation/.venv/bin/activate
source ~/hackaton_proj/go2-guide/navigation/ros2_ws/install/setup.bash
```

## 1. 単体テスト

```bash
cd ~/hackaton_proj/go2-guide/navigation/ros2_ws
python -m colcon test --packages-select go2_perception go2_obstacle_detection_sim \
  --event-handlers console_direct+
colcon test-result --verbose
```

| テストファイル | 確認すること |
|---|---|
| `go2_perception/test/test_geometry.py` | 座標変換、点群の切り出し、画素→方位、検出枠→距離 |
| `go2_perception/test/test_detection.py` | 画像変換、通知JSON、同じ物体の再通知の抑制 |
| `go2_perception/test/test_guidance.py` | 直進・左折・右折・まもなく到着の判定 |
| `go2_perception/test/test_map_builder.py` | PCDの読み込み、地図の格子・PGM・YAMLの書き出し |
| `go2_perception/test/test_navigation_state.py` | goal交代、通信断、実測速度分類、迂回推定の根拠 |
| `go2_perception/test/test_ros_nodes.py` | Humble実メッセージ/TF：取消・古い経路・TF失敗・YOLOスタブと点群の接続（Go2形式のring uint16を含む）・診断保存 |
| `go2_perception/test/test_camera_bridge.py` / `test_distance_check.py` | 校正YAML検証、距離誤差統計、検出なしの区別 |
| `go2_perception/test/test_sport_motion.py` / `test_collect_session.py` | 教材の位置差分、命令観測、自動収集・欠落の保存 |
| `go2_obstacle_detection_sim/test/test_classroom_world.py` | 架空の教室の地図で、壁が占有・出発地と目的地が自由・ロボットが通れる道がある／仮想LiDARの距離と向き |

最後に`Summary: N tests, 0 errors, 0 failures, 0 skipped`のように失敗0件と表示されれば成功です。

## 2. 架空の教室の地図を作って見る

```bash
ros2 run go2_obstacle_detection_sim make_test_map
xdg-open /tmp/go2_obstacle_detection_sim/test_classroom.pgm   # 画像ビューアーで開く
```

`/tmp/go2_obstacle_detection_sim/`に次の3つができます。

- `test_classroom.pcd`：架空の教室を「スキャンした」点群（経路担当が受け取る点群の代わり）
- `test_classroom.pgm`：地図の画像。白＝通れる、黒＝障害物、灰＝不明
- `test_classroom.yaml`：Nav2 map_server用の設定

教室の配置（上から見た図、8m×6m）：

```text
y=6 ┌──────────────────────────────┐
    │        ▣           ▣         │   ▣ 椅子
    │      ████        ████     G  │   █ 机
    │                              │   S 出発地(1.0, 3.0)
    │ S →→→→→→→ 通路 →→→→→→→→      │   G 目的地(7.0, 5.0)
    │                              │
    │      ████        ████        │
    │        ▣           ▣         │
y=0 └──────────────────────────────┘
   x=0                            x=8
```

## 3. シミュレーションの起動

端末1（仮想ロボット・Nav2・turn_guide・RVizをまとめて起動）：

```bash
ros2 launch go2_obstacle_detection_sim sim.launch.py
```

RVizの画面には次のものが表示されます。

| 表示 | 意味 |
|---|---|
| 白黒の地図 | 架空の教室から作った地図（/map） |
| 灰色の箱 | 地図にある壁・机・椅子 |
| 赤色の箱 | クリックで追加した椅子（地図にない動的な障害物） |
| 水色の点 | 仮想LiDARの点群 |
| 色の付いた格子 | Nav2のcostmap（障害物とその周りの危険な範囲） |
| 線 | Nav2が計算した経路（/plan） |

端末2（目的地をNav2へ送る）：

```bash
ros2 run go2_obstacle_detection_sim send_test_goal
```

RVizの上部にある「Nav2 Goal」ボタンで、地図上の好きな場所を目的地にすることもできます。

端末3（任意：進行方向のTopicを直接見る）：

```bash
ros2 topic echo /navigation/turn_direction
```

## 4. 確認シナリオ

| 手順 | 操作 | 期待される結果 |
|---|---|---|
| 1 | 端末1でlaunchを起動 | RVizに教室の地図とロボットが表示される。端末1に`進行方向：NO_PATH` |
| 2 | 端末2で`send_test_goal` | 経路の線が表示され、ロボットが通路を右へ進む。端末1に`進行方向：STRAIGHT` |
| 3 | ロボットが通路を進んでいる間に、RVizの「Publish Point」を押し、ロボットの前方の通路（例：x=4.1, y=3.0付近）をクリック | 赤い椅子が現れ、水色の点とcostmapに反映される。経路が迂回するものに変わり、端末1に`進行方向：LEFT`または`進行方向：RIGHT` |
| 4 | そのまま待つ | ロボットが椅子を避けて目的地へ向かう。近づくと`進行方向：ARRIVING`、端末2に`目的地に到着しました` |
| 5 | 赤い椅子をもう一度「Publish Point」でクリック | 椅子が消える。ロボットのLiDARが通過すると、costmapからも消える |

補足：

- Nav2は約1 Hzで経路を計算し直すため、椅子を置いてから経路が変わるまで少し時間がかかります。
- 通路を完全にふさぐと、Nav2の既定の復旧動作（その場での回転・後退・待機）が起きることがあります。
- 経路の方向が判定の境目（30度）付近にあると、`直進`と`左折`などが短時間に切り替わることがあります。

## 5. このシミュレーションで確認できないこと

- **object_detector（YOLO・カメラ）**：仮想カメラ画像がないため、シミュレーションでは起動しません。
- **Go2の実際の動き**：仮想ロボットは物理演算なしで、指令された速度どおりに動きます。
- **実際のLiDARの特性**：仮想LiDARは雑音がなく、点の密度も実機（Unitree L1など）と異なります。
- **自己位置推定**：mapとodomを一致させ、位置の真値を使っています（AMCLなどは使いません）。
- **Nav2の設定**：シミュレーション用にNav2の既定値（TurtleBot3向け）を一部変えただけで、Go2実機用の設定ではありません。

## 6. うまく動かないとき

| 症状 | 確認すること |
|---|---|
| `Package 'go2_obstacle_detection_sim' not found` | 端末で`install/setup.bash`をsourceしたか |
| RVizに地図が出ない | 端末1のログにmap_serverのエラーがないか、`/tmp/go2_obstacle_detection_sim/`に地図ができているか |
| ロボットが動かない | `ros2 topic echo /cmd_vel`で速度指令が出ているか、端末1にNav2のエラーがないか |
| RVizが非常に遅い | Parallelsなどの仮想マシンでは3Dアクセラレーションの設定を確認する |

`test_field_support.py`は混合型点群、3点支持の近接判定、未来header/欠落/TF不調、内部変換と床平面推定を確認します。
実機bag3本（計2,726スキャン）のオフライン再解析結果は`docs/field_validation_20261118.json`です。
カメラ画像・巻尺真値がないため、YOLO認識率や物体ごとの絶対距離精度は未検証です。
