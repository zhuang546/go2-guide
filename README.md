# go2-guide
Go2 Guide — A Robotic Guide Dog Prototype

## クイックスタート（Ubuntu 22.04 + ROS 2 Humble）

```bash
git clone https://github.com/zhuang546/go2-guide.git && cd go2-guide
bash scripts/setup_once.sh                       # 一度だけ：apt・unitree_ros2・venv・設定・ビルド・案内音声
bash scripts/run_guide.sh D10 F03 --speed 0.15   # 出発マットD10から目的地F03へ（--plan-onlyで経路計算だけ）
```

- 各自のPCの設定（Go2と接続したNIC名など）は`scripts/go2_local.env`に書きます（Gitに入りません）。
  環境変数`GO2_NETWORK_INTERFACE`でも指定でき、未設定なら192.168.123.xのアドレスを持つNICを自動で探します。
- Go2の接続キーとOpenRouterのキーは`interaction/go2_voice/.env`に書きます（Gitに入りません）。
- 同じ端末で続けて`ros2`コマンドを使う場合は`source scripts/env_go2.sh`。
- 案内音声（WAV）が無い・文言が変わった場合、`run_guide.sh`がキーとffmpegがあれば自動で作成します。
- 「LaserScanの時刻・座標系が不正です」で止まる場合はPCとGo2の時計のずれです。Go2を接続した状態で`bash scripts/sync_clock_to_go2.sh`を実行します（VMはMacのスリープ復帰後にずれやすい）。
- 動作の詳細とオプション：[navigation/ros2_ws/src/go2_guide/README.md](navigation/ros2_ws/src/go2_guide/README.md)
- プロジェクトの概要：[docs/PROJECT_OVERVIEW_jp.md](docs/PROJECT_OVERVIEW_jp.md)
