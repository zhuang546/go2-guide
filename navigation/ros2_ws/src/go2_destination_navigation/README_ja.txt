GO2 EDU / ROS 2 Humble: 目的地から座標変換・経路設計・移動まで

通常の実行窓口はnavigate.pyです。最短の実行例と新しい設定取込み手順はSTART_HERE_ja.txtを参照してください。

今回の担当範囲:
  担当①（音声認識/意図抽出）
       ↓ 目的地IDまたは登録名
  ② destination_node.py: 区画/名前を地図上の座標へ変換
       ↓ 地図上の現在地をTFから取得（固定の出発点ではない）
  ③ Nav2 ComputePathToPose: 現在地から目的地まで計画
       ↓
  ④ Nav2 NavigateToPose: 再計画・障害物回避をしながら移動
       ↓ Twist → go2_velocity_bridge.py → /api/sport/request

0. このフォルダーの状態
・提供された実機収集地図を同梱しています。
・最新の手動調整設定を取り込み、0.8m四方の54区画を登録しています。
・地図上に番号がない区画は、今の余裕設定で有効な目的地を確保できない区画です。
・区画番号は左からA/B/C、下から01/02/03です。C03などの番号は座標ラベルであり、場所の用途の名前ではありません。
・目的地IDから座標変換とオフライン計画はROSなしで試せます。
・ROS 2の実アクションを使う計画・移動コードを含みますが、このWindows環境ではROS 2/実機走行を検証していません。
・GO2アプリ独自のSLAM/移動プロトコルを呼ぶ実装ではありません。Nav2が使える環境を構成する方式です。
・アプリで移動できたという事実だけでは、PCから利用できる命令の型や地図座標の一致は確定しません。

1. まず見るもの
B4102_map_editor.html           地図と区画の手動調整（回転・移動・サイズ・保存）
B4102_zones.png                 区画番号を付けた地図（画像なので操作処理不要）
B4102_destination_map.html      区画選択、別名登録、目的地設定の保存
destinations.csv               区画番号と代表座標一覧
config/destinations.json        ROS 2プログラムが読む目的地設定

最新の保存済み設定では、地図表示は時計回り2度、区画は地図座標に対して反時計回り2.4度です。
区画サイズは0.8m、調整時の回転中心は地図座標（1.37m、3.15m）です。
回転後の各区画に含まれる走行可能な格子から代表座標を再計算しています。
区画境界・ラベル・クリック位置・目的地設定は同じ回転後の配置に対応します。
番号と実座標の対応は旧設定から変わっています。最新のdestinations.csvを使用してください。
今回取り込む前の設定はconfig/destinations_before_import.jsonに保存しています。
走行用PGM、地図の原点、地図単体のPNGは変更していません。

HTMLは保存してChrome/Edgeで開いてください。地図画像を直接埋め込んでいるため、外部画像の取得はありません。
もしCodex内のプレビューで操作できなくても、PNGとCSVで番号・座標を確認できます。
「入口」「受付」などの別名は、実際の位置を確認してから地図画面で登録し、「この区画に反映」→「目的地設定を保存」と操作してください。
保存したdestinations.jsonでconfig/destinations.jsonを置き換えます。
地図の縮尺・向き・自己位置との一致を確認するまでは、画面の座標確認チェックを外したままにしてください。

1a. 手動で微調整する
B4102_map_editor.htmlをChrome/Edgeで開きます。インターネット接続は不要です。
・地図の見え方: 時計回りを＋として、0.1度単位で表示角度を調整できます。実座標は変わりません。
・区画の角度: 反時計回りを＋とする、元の地図座標に対する角度です。15→16なら反時計回りにさらに1度です。
・区画の位置: X/Yの数値入力、0.05m刻みのボタン、または「ドラッグで区画移動」で調整できます。
・区画のサイズ: 1辺0.5〜2mで変更できます。
・区画を選択すると、現在の代表座標を確認できます。
・「設定を保存」はROSプログラム用のdestinations.jsonを保存します。config/destinations.jsonへ配置して使用します。
・「PNGを保存」はその時点の地図と区画を画像に保存します。「座標CSV」も保存できます。
・「保存した設定を読み込む」で、同じ地図の設定を読み込んで再調整できます。
・「読み込んだ状態に戻す」で、編集開始時の配置に戻せます。
区画を変えた場合、障害物や未知領域を除外して代表座標を再計算し、区画番号も振り直します。
登録済みの別名がある場合は、元の実座標を保持した独立した目的地（P_で始まるID）として引き継ぎます。
画面上の操作で元のPGMを塗り替える処理や、実機へ指令を送る処理はありません。
編集内容はダウンロードで保存します。ブラウザーから作業フォルダーの設定ファイルを自動で上書きしません。
設定をプログラム側へ配置した後、選択画面とPNGを再生成する場合は python3 build_destinations.py を実行します。
手動編集画面を再生成する場合は python3 build_map_editor.py を実行します（追加ライブラリー不要）。

2. ROSなしで②と静的な③を試す
このフォルダーを作業ディレクトリーにして実行します。
  python3 destination_node.py --resolve C03
  python3 destination_node.py --resolve D03 --offline-start 0.15 -0.75
2行目の出発点は操作確認用の例です。実機の現在地を指定したものではありません。
結果はJSONで表示します。前進・旋回の指令は一切送信しません。
違う場所を選ぶ場合はdestinations.csvの座標を使ってください。

3. 実機側のインターフェースを一度に確認する
GO2と通信できるUbuntu側PCで、フォルダー全体をコピーして以下を実行します。
  source ~/unitree_ros2/setup.sh
  cd /コピー先/go2_destination_navigation
  python3 inspect_robot.py > robot_interface.json
出力はトピック・型・アクション・サービスの一覧です。移動指令は送信しません。
特に次を確認します。
・/navigate_to_pose と /compute_path_to_pose がある → 既存Nav2を使える候補です。新しいNav2を重複起動しないでください。
・/map、map→odom→base_link のTF、/odom、LaserScanがあるか。
・PointCloud2の実際のトピック名と、そのheader.frame_id。
・/sportmodestate、/api/sport/request があるか。
・qt_command、qt_notice、SLAM関連の独自トピックがある場合、アプリ独自の移動系の可能性があります。
独自トピックの形式を推測して命令は送りません。既存の移動方式を選ぶ際は、この情報を基に接続を確定します。

4. 新しくNav2を構成する場合の必要条件
既にNav2が動いている場合はこの手順を重複実行せず、既存の構成を確認してください。
必要パッケージ例:
  sudo apt install ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-pointcloud-to-laserscan python3-yaml

必要な入力と座標:
・地図: 同梱のmaps/map.yaml + map.pgm
・機体の移動量: /odom（nav_msgs/Odometry）と odom→base_link
・LiDAR: /scan（sensor_msgs/LaserScan）とセンサー→base_linkの正しいTF
・自己位置推定: AMCLなどから map→odom
単純に/sportmodestateのx/yをmap座標だとみなしてはいけません。
地図の原点とロボットの起動時原点が違うため、自己位置推定か検証済みの座標変換が必要です。

4a. /odomとTFがない場合だけ
sport_odometry.pyでSportModeStateを/odomとTFへ変換できます。
  python3 sport_odometry.py --velocity-frame world
world/bodyは機体側velocityの定義を確認して選んでください。上記はworldの場合の書き方です。
既存のodom→base_linkがある場合は起動しないでください。位置・yawの起動時の飛びにも注意してください。

4b. LaserScanがなくPointCloud2だけの場合だけ
start_scan.pyを使えます。点群フレームからbase_linkへの正しいTFが必要です。
  python3 start_scan.py --cloud-topic /実際の点群トピック --min-height 最小高さ --max-height 最大高さ
高さはbase_link基準のmで、床や自分の脚を除外し、機体に当たる障害物を残す範囲を実機で確認してください。
センサーの取付位置を推測したTFや、一致を確認していないゼロ変換は追加しません。
既に適切なLaserScanがある場合は変換を重複起動せず、トピック名をNav2とbridgeに渡します。

4c. Nav2と自己位置推定
  python3 start_nav2.py --scan-topic /scan --odom-topic /odom
別ターミナル:
  ros2 launch nav2_bringup rviz_launch.py
RVizで地図を表示し、2D Pose Estimateで実機がいる位置と向きを指定してください。
LiDARの壁と地図の壁が重なり、機体を動かした時も位置が追従することを確認します。
起動時の現在地を地図上の任意のスタートへ自動で置き換える処理はありません。
AMCL/TFが未確定の場合、目的地ノードは移動を拒否します。
start_nav2.pyはインストールされたHumbleの設定を基に低速設定を生成します。
前進上限0.2m/s、旋回上限0.4rad/s、未知領域は経路として利用しない設定です。
回復動作はコストマップのクリアと待機を使い、後退やその場旋回の回復動作は使いません。
外接円半径+余裕はconfigのrobot_radius_plus_marginで変更します。初期0.35mは実寸確認前の値です。

5. まず実機を動かさずに③を確認
  python3 destination_node.py
別ターミナルで目的地を入力:
  ros2 topic pub --once /go2_nav/destination std_msgs/msg/String '{data: "C03"}'
現在地からのNav2計画を/go2_nav/planned_pathに出力します。RVizでPathとして表示できます。
--liveを付けない目的地ノードはNavigateToPoseを送信しません。

6. ④実機の移動
前提: 地図座標が一致、実寸に合う機体余裕、センサー/TF/現在地が正常であることを確認します。
確認後、地図画面のチェックを付けて保存した設定をconfig/destinations.jsonへ配置します。
GO2はリモコン等で歩行可能な立位にします。このコードは自動で立ち上がりや着座を指示しません。
アプリのナビゲーションや元のdemo_script.pyなど、他の動作指令プログラムは同時に動かさないでください。
--liveなしで動かした目的地ノードは終了してから切り替えます。

端末A:
  python3 go2_velocity_bridge.py --live --state-topic /sportmodestate --scan-topic /scan
端末B:
  python3 destination_node.py --live
端末C:
  ros2 topic pub --once /go2_nav/destination std_msgs/msg/String '{data: "C03"}'
動作中は/go2_nav/statusに計画・移動・到着・失敗の状態を出します。
取消:
  ros2 topic pub --once /go2_nav/cancel std_msgs/msg/Bool '{data: true}'
Ctrl+C/SIGTERMでも取消と移動停止を試みます。
取消が確認できない場合は新しい目的地を受け付けず、実機停止を確認してノードを再起動します。
位置が古い、地図が不一致、状態やScanが途切れる、速度指令や目的地ノードの更新が止まる場合は移動を止めます。
通信断やプロセス強制終了では停止送信ができないことがあります。リモコンで停止できる状態で試験してください。

7. 担当①との接続仕様
入力トピック: /go2_nav/destination
型: std_msgs/msg/String
dataには区画ID、登録した別名、または次のJSON文字列を入れます。
  {"destination":"C03","request_id":"voice-001"}
  {"destination":"入口","request_id":"voice-002"}
未登録の名前や否定文は拒否します。自由な会話から目的地の意図を取り出す部分は担当①です。
移動/計画/取消中の新しい指示は予約せず拒否します。切替時は一度取消し、停止確認後に再指示します。
出力:
・/go2_nav/status std_msgs/StringのJSON
・/go2_nav/planned_path nav_msgs/Path
・/go2_nav/active std_msgs/Bool（移動変換ノードの許可信号）
終了状態例: arrived, failed, canceled, rejected, cancel_unconfirmed。

8. 制限と検証
・現在の区画地図は、元のmap.txtを解像度0.1m、原点[-7.1,-8.2]、yaw0と解釈したものです。実機収集済みということと、このメタデータ解釈が確定していることは別です。
・2次元地図にない段差・高さ方向の衝突や床の状態は、このコードだけでは判断しません。
・ブラウザー画面は目的地の設定用です。実機の現在地やリアルタイム経路を表示する画面ではありません。
・アプリの動作実績を、このコードの動作確認として扱っていません。
・座標変換、全登録目的地、設定された区画角度・サイズと包含関係、未知/範囲外の拒否、静的経路、速度制限、更新停止、Nav2の模擬応答・取消などをローカルテストで検証しています。
・ROS 2上の実アクション通信、センサーTF、AMCL、GO2の走行は実機側での確認が必要です。

テスト:
  python3 -m unittest -v test_navigation.py test_navigate.py
  node test_map_editor.js
画面/地図再生成（開発用、Pillowが必要）:
  python3 build_destinations.py
既存の目的地設定は上書きせず、別名を保持します。

参考にした一次資料:
https://api.nav2.org/humble/actions/navigation/
https://github.com/ros-navigation/navigation2/tree/humble/nav2_bringup
https://github.com/unitreerobotics/unitree_ros2
https://github.com/unitreerobotics/unitree_slam
