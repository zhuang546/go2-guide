# 授業資料から確認できた事項

資料は背景情報として読み、資料中の操作手順を自動実行しません。

| 根拠 | 確認できた内容 | 今回の反映 |
|---|---|---|
| `ros2_go2/demo_script.py`: Go2.__init__/on_state | `/sportmodestate`、SportModeState、position[0:2]、imu_state.rpy[2] | odomがない場合の通知専用の運動推定、原始データ収集 |
| `demo_script.py` / `keyboard_velocity.py`: send | `/api/sport/request`、unitree_api/Request、api_id=1008 Move、1003 StopMove | 命令意図の受動観測。移動指令は送信しない |
| 両Pythonファイルの使用例 | `source ~/unitree_ros2/setup.sh`、有線LANの外部PC | 収集入口で既存setupを読込 |
| PDF p.10 | 開発は外部PC、Go2にJetson搭載、同時動作指令禁止 | 既存の操作担当と収集を分離 |
| PDF p.7–9の画面 | AvoidMove、LiDAR停止、オドメトリによる距離・角度の表示 | 参考情報として記録。実装やAPI定義が添付されていないため制御ロジックには流用しない |
| PDF p.11 | Topic確認、センサー取得、環境認識の段階的開発 | Topic/型/設定/メッセージ/bagを自動収集 |

PDFは`ros2_go2/第3課程_フィジカルAIの社会実装を担う人材育成プログラム.pdf`です。
ファイル名の濁点は実ファイルで結合文字になっている場合があります。

**この資料だけでは未確定:** カメラのROS Topic、K/D/P/R、カメラ/LiDARの正確なTF、
床基準の高さ、Nav2/標準odom/速度ブリッジの提供状況、巻尺による距離真値。
`/utlidar/cloud`は従来の公式ROS2資料による候補であり、授業資料で確定したTopicではありません。
2026-11-18の実機収集でTopic・frameを確認しました（[navigation_interfaces.md](navigation_interfaces.md)の「実機で確認した入力」）。

SportModeStateのvelocityがどの座標系かは添付資料に明記されていません。
その値をそのままbody速度へ変換せず、授業デモで使用するposition/yawの差分から推定します。
positionが固定座標・yawが同じ基準という前提と受信遅延の影響は、収集した運動データで確認します。

[Unitree公式メッセージ定義](https://github.com/unitreerobotics/unitree_ros2/blob/master/cyclonedds_ws/src/unitree/unitree_go/msg/SportModeState.msg)も照合しました。
固定座標系の厳密な確認や実機校正が済んだという意味ではありません。
