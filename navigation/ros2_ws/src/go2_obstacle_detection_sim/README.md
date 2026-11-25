# go2_obstacle_detection_sim（テスト・デモ専用）

> **このパッケージはテスト・デモ専用です。実機では使用しないでください。**
> 架空の教室データ（`worlds/test_classroom.yaml`）は、実際の教室をスキャンしたものではありません。

障害物担当のパッケージ`go2_perception`を、架空の教室と物理演算なしの仮想ロボットで確認するためのシミュレーターです。
使い方は[navigation/TESTING.md](../../../TESTING.md)を参照してください。

| ファイル | 内容 |
|---|---|
| `worlds/test_classroom.yaml` | 架空の教室（壁・机・椅子・出発地・目的地）。地図と仮想LiDARの両方の元になる |
| `go2_obstacle_detection_sim/classroom.py` | 教室データの読み込み、仮想スキャン点群、仮想LiDARの計算（ROS非依存） |
| `go2_obstacle_detection_sim/make_test_map.py` | 教室データ → 仮想スキャン点群(PCD) → go2_perceptionの`build_map` → 地図 |
| `go2_obstacle_detection_sim/fake_robot_node.py` | 仮想ロボット：/cmd_velで移動、TF・/odom・仮想LiDAR点群を配信、クリックで椅子を追加・削除 |
| `go2_obstacle_detection_sim/send_test_goal.py` | 教室データの目的地をNav2へ送る |
| `config/nav2_sim_overrides.yaml` | Nav2既定設定（Humble）から変更する項目 |
| `rviz/sim.rviz` | RVizの表示設定（Nav2既定の表示を元に変更） |
| `launch/sim.launch.py` | 地図の生成、map_server、仮想ロボット、Nav2、turn_guide、RVizをまとめて起動 |
| `test/test_classroom_world.py` | 架空の教室の地図と仮想LiDARの単体テスト |

シミュレーター用のTopicには`/obstacle_detection_sim/`を付け、実機のTopicと混ざらないようにしています。
