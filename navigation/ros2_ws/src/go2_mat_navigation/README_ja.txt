GitHubアップロード用：GO2 マット地図ナビゲーション

最初に読むファイル：このREADME_ja.txt
実行の窓口：mat_navigate.py／初期位置とNav2の起動：start_mat_navigation.py
開発用PCのROS 2 Humble・Nav2・Unitree環境が準備済みであることを前提とします。
ファイルをばらさず、このフォルダーの構成を保って使用してください。

マット地図でGO2を目的地へ移動させる
更新：2026年12月2日

1. 使用する地図
横14枚×縦27枚、1枚0.5m四方。全体7.0m×13.5mです。
図の左下の外周角が原点、右が+X、上が+Yです。
列A〜N、行01〜27、座標は各マットの中心です。
G14=(3.25,6.75)、B02=(0.75,0.75)、B03=(0.75,1.25) [m]。

mat_map/classroom_mat_map.html        全378枚の番号・中心座標を確認する画面
mat_map/navigation_map.pgm, .yaml    実際の走行用地図（5cm/画素）
mat_map/config/destinations.json     マット用目的地・縮尺・座標原点の設定

家具・人などの障害物は事前登録していません。
走行用地図の外周1画素は、マット範囲外へ出ないための境界として通行不可にしています。
格子線やマット番号は障害物として登録していません。
仮の機体半径と余裕の合計0.35mを使用しています。実際の機体と運用に合わせて確認してください。
この設定では境界に近い78枚を目的地から除外し、300地点を登録しています。
登録済みでも、LiDARで障害物を検出した場合には通れないことがあります。

2. 開発用PCで、navigate.pyがあるフォルダーを開く
以降のコマンドはそのフォルダーのUbuntu端末で実行します。
  cd ~/hackaton_proj/go2-guide
  source navigation/.venv/bin/activate    # 音声を使う場合。システムPython 3.10の環境でも走行できる
  cd navigation/ros2_ws/src/go2_mat_navigation
  export GO2_NETWORK_INTERFACE=enx00e04c6803d9  # ip -br linkで実際の有線NIC名を確認
  source ./source_go2_humble.bash
このスクリプトが/opt/ros/humble/setup.bashと~/unitree_ros2/cyclonedds_ws/install/setup.bashを順に読み込み、
Cyclone DDSを有線NICに設定します。Go2と同じROS_DOMAIN_ID（通常0）にしてください。
開発用PCでUnitreeワークスペースの場所が異なる場合は、そのPCの環境設定を読み込んでください。

2a. 初期位置と目的地を1コマンドで指定する
既存のNav2・SLAM・Scan/TFの発行を終了し、Go2を実際に指定位置と向きに合わせて止めてください。
例：D10の中心から図の右向き（0度）で開始し、F10へ向かう場合。
  python3 mat_navigate.py --initial-mat D10 --initial-yaw-deg 0 --initial-position-verified --goal F10
上のコマンドは経路計算までです。地図・実機の位置・向き・通路と停止手段を現場で確認した後の実機移動：
  python3 mat_navigate.py --initial-mat D10 --initial-yaw-deg 0 --initial-position-verified --goal F10 --live --map-verified
同じコマンドがLiDAR TF、/scan、/utlidar/robot_odomからのodom TF、初期位置、Nav2を起動・終了します。
Go2の点群・オドメトリはgo2_restamp.pyがPCの時計の時刻へ直し、/go2_nav/cloud・/go2_nav/odomとして使います。
実機モードではSportリースを自動で使い、リースが有効な間だけ移動指令を送ります。
この自動準備は同じGo2の実機設定（go2_perception/config/go2_field.yaml）と点群の高さ範囲を使います。
必要な変換パッケージが未導入ならUbuntuで ros-humble-pointcloud-to-laserscan を導入してください。
別機体や既存のScan/TFを使う場合は --use-existing-inputs を追加し、必要なら --odom-topic を指定します。
中心以外は --initial-xy X Y を使います。移動後の再実行時は、その時点の位置と向きで指定してください。
PCとGo2の時計は合わせなくて構いません（go2_restamp.pyが時刻を直します）。止まる場合は準備検査の理由とlogs/を確認してください。

2b. 到着・中止をGo2のスピーカーから日本語で案内する（任意）
端末と/go2_nav/statusには実行結果を常に出します。音声を使う場合はinteraction/go2_voice/README.mdの
WebRTC接続設定を準備し、リポジトリのルートで一度だけ日本語のWAVを作ります。
  source navigation/.venv/bin/activate
  python3 -m integration.mat_result_voice prepare
2aの実機コマンドに --speak-result を追加すると、ブリッジ終了後に「目的地に到着しました。」
または「目的地に到着できなかったため、案内を中止します。」を再生します。1件の目的地を指定する場合に使えます。
WAV作成にはOpenRouter設定とffmpegが必要です。走行時はWAVを再利用します。
再生にはGo2のWebRTC接続が必要です。他のWebRTC音声プログラムを閉じてから使用してください。
音声でエラーが起きても、端末には走行の結果と終了コードが残ります。

2c. 障害物・RViz・音声案内と一括で起動する（統合起動）
走行エンジン（go2_local_nav.py。LiDARで避ける・止まる）、障害物担当のgo2_perception（カメラ・YOLO、
進行方向の判定）、RVizの案内表示、日本語の音声案内を同時に起動する入口がgo2_guideパッケージです。
  ros2 run go2_guide guide D10 F03
詳細はnavigation/ros2_ws/src/go2_guide/README.mdを参照してください。内部では次と同じです。
  python3 mat_navigate.py --initial-mat D10 --initial-yaw-deg 0 --initial-position-verified --goal F03 \
    --live --map-verified --with-perception --rviz --voice go2
走行エンジンのしくみ・実機での走らせ方・ログの読み方はnavigation/docs/local_nav.mdにあります。
走行速度はCLIでは指定しません。最高速度は前進0.45m/s・旋回0.9rad/s（local_nav.pyのNavConfig）です。
以前のNav2に戻すとき（GO2_NAV_ENGINE=nav2）は、前進0.6m/s・旋回1.5rad/s（motion_guard.py）です。
Go2内蔵の障害物回避は安全装置として常に有効のまま（実機走行中も無効にしない）です。
カメラで見つけた人の前では、既定では停止しません（通路の脇に座っている人でも止まり続けたため）。
perception.yamlのperson_stopをtrueにすると/navigation/holdで停止し、検出が5秒を超えて途切れると走行を中止します。
障害物の案内・音声のプログラム自体が終了した場合は、走行を中止します。
--voiceは到着・中止も読み上げるため、--speak-resultとは同時に使えません（Go2のWebRTCは1接続）。

3. ROSなしで地図・座標・静的な経路を確認する
  python3 mat_navigate.py --list
  python3 mat_navigate.py --goal G14 --resolve-only
  python3 mat_navigate.py --goal B03 --offline-start-mat B02
最後のコマンドは空白地図上の計算確認です。実機の初期位置設定や障害物検出は行いません。

4. センサーと位置情報を用意する
必要：/scan（LaserScan）、/odom（Odometry）、odom→base_link、base_link→LiDARの正しいTF。
実機移動には/sportmodestateと/api/sport/requestも必要です。
  ros2 topic list -t
  python3 mat_navigate.py --check
点群しかない場合はstart_scan.pyで変換できますが、トピック・高さ範囲・センサーのTFは実機に合わせてください。
/odomがない場合はsport_odometry.pyが補助になります。ただしvelocityの座標系world/bodyを確認して指定します。
既存のodom→base_linkがある場合に重複起動しないでください。
--use-existing-inputsで既存の入力を使う場合は、時計をGO2・PC・センサー間で合わせてください。

5. 初期位置を実機に合わせて地図・Nav2を起動する（端末A）
例：GO2のbase_linkの基準点をB02の中心に置き、図の右向きにして停止させる。
0度=図の右、90度=図の上、180度=図の左です。
  python3 start_mat_navigation.py --initial-mat B02 --yaw-deg 0 --initial-position-verified
細かい座標を使う場合：
  python3 start_mat_navigation.py --initial-xy 0.75 0.75 --yaw-deg 0 --initial-position-verified
どちらか1つだけ実行し、端末Aは起動したままにします。
指定座標にロボットを移動させる処理ではありません。人が実機をその位置・向きに合わせます。
--initial-position-verifiedは実際の対応付けを確認したことを示します。

この方式ではAMCL/SLAMを起動しません。初期位置を基準にGO2のオドメトリを地図へ変換します。
既存のNav2、SLAM、map→odomの固定TF、初期位置プログラムは終了しておいてください。
センサー・TFの事前確認や補助プロセスが失敗した場合は開始しません。記録はlogs/にあります。
起動内容だけ確認する場合は--initial-position-verifiedの代わりに--dry-runを指定できます。

6. 現在位置・障害物を確認して経路だけ計算する（端末B）
端末BでもROS/Unitreeの環境を読み込んでから：
  ros2 launch nav2_bringup rviz_launch.py
RVizのFixed Frameはmap。/map、/scan、/global_costmap/costmap、TFを表示してください。
Pathを/go2_nav/planned_pathに設定し、別端末で：
  python3 mat_navigate.py --goal B03
これは現在地から経路を計画するだけで、機体は動きません。
AMCLを使わないので、RVizの2D Pose Estimateで初期位置を変更する方式ではありません。
位置・向きがずれていたら、機体を停止して端末Aを終了し、実際の位置・向きで起動し直します。

7. 最初は近い目的地へ移動する（端末B）
周囲を確認し、GO2を歩行可能な立位にします。
アプリの自動移動やリモコンでの移動操作を終了し、リモコンで停止できる人を配置してください。
  python3 mat_navigate.py --live --map-verified --goal B03
本体のサービスがSport指令トピックを共有している場合は、リース対応の実機で次のように実行します。
  python3 mat_navigate.py --live --sport-lease --map-verified --goal B03
リースの取得・更新に失敗した場合は走行許可を取り消します。速度指令の送信元も1つに限ります。
目的地を繰り返し入力する場合：
  python3 mat_navigate.py --live --map-verified
入力例：G14、G14へ移動して、停止、終了。
--map-verifiedは原点・向き・マット実寸と実機表示が一致すると確認した場合だけ指定します。
GO2へのMove変換は自動起動します。初回は短距離で、最終位置と到着判定を確認してください。

8. 経路計画・回避・停止
Nav2のコストマップへLiDAR障害物を重ね、対応するNavFnではA*を使用します。
1秒ごとに経路を再計画し、局所的な走行制御でも障害物を回避します。
障害物は観測によって更新します。見えなくなっただけで既知の障害物を一括消去する回復処理は使いません。
通行可能な経路がない、データが古い、位置情報が途切れた場合には停止・取消を試みます。
「最適」は現時点の観測とコスト設定に対する経路であり、未観測の障害物を含む最短経路を保証しません。
Ctrl+Cや対話モードの「停止」で取消・停止を試みます。リモコンでの停止手段も確保してください。
端末Aを終了する前に、先に端末Bの移動を停止して終了してください。

9. 制約
オドメトリ方式では歩行の滑りなどで位置誤差が蓄積します。短距離で精度を確認してください。
前進速度は0.6m/s、旋回速度は1.5rad/sです（Nav2の設定。GO2移動変換では上限で切りません）。GO2が反応しない遅い指令は、前進0.2m/s・その場旋回0.3rad/sへ持ち上げます。
到着はNav2の成功と地図上の実測位置（0.3m以内）で確認します。向きは判定せず、ゴールの向きは経路の最後の進行方向にします
（マットの向きに合わせる旋回で到着できなかったため。2026-12-09実機）。
走行には制限時間を設けません。進まない場合はNav2の進捗判定（統合起動では30秒）と再試行の後に失敗で終わります。
経路計画は15秒を上限とします。
機体を持ち上げる・位置情報をリセットする・通信が途切れるなどした場合は、停止して初期位置を設定し直します。
小さい誤差の蓄積は自動検出できません。絶対位置の精度が必要な場合は別の位置補正が必要です。
障害物をLiDARで検出できること、センサーの視野・高さ・座標変換が実際の環境に合うことが前提です。

このフォルダーはマット地図専用です。1コマンドでのセンサー準備と音声を使う場合は、
LiDAR設定と音声モジュールも参照するため、go2-guideリポジトリ全体を使用してください。
端末の単体テスト（ROSと実機は不要）：python3 -m unittest -v test_mat_navigation.py
実行の窓口はmat_navigate.pyとstart_mat_navigation.pyです。navigate.pyなどは内部で使用する補助プログラムです。
start_scan.pyとsport_odometry.pyは、開発用PCに該当するデータ配信がない場合だけ使う補助プログラムです。

10. マット寸法を変更する場合
mat_map/layout.jsonのmat_size_mが1枚の一辺[m]です。現在は0.5です。
地図・座標・表示画像は、移動プログラムを終了してから次で一括再生成します。
  python3 generate_mat_map.py
再生成にはPillowが必要です（Ubuntuではsudo apt install python3-pil）。通常の走行には不要です。
解像度resolution_mはマット寸法とは別で、現在0.05m/画素です。変更後は初期位置を合わせ直します。
地図のハッシュ、目的地座標、CSV・HTML・PNGを更新し、map_coordinates_verifiedをfalseへ戻します。
検証：python3 -m unittest -v test_mat_navigation.py test_mat_layout.py
