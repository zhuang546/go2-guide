GitHubアップロード用：GO2 マット地図ナビゲーション

最初に読むファイル：このREADME_ja.txt
実行の窓口：mat_navigate.py／初期位置とNav2の起動：start_mat_navigation.py
開発用PCのROS 2 Humble・Nav2・Unitree環境が準備済みであることを前提とします。
ファイルをばらさず、このフォルダーの構成を保って使用してください。

マット地図でGO2を目的地へ移動させる
更新：2026年12月2日

1. 使用する地図
横14枚×縦27枚、1枚0.4m四方。全体5.6m×10.8mです。
図の左下の外周角が原点、右が+X、上が+Yです。
列A〜N、行01〜27、座標は各マットの中心です。
G14=(2.6,5.4)、B02=(0.6,0.6)、B03=(0.6,1.0) [m]。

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
  source ./source_go2_humble.bash
開発用PCでUnitreeワークスペースの場所が異なる場合は、そのPCの環境設定を読み込んでください。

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
時計はGO2・PC・センサー間で合わせてください。

5. 初期位置を実機に合わせて地図・Nav2を起動する（端末A）
例：GO2のbase_linkの基準点をB02の中心に置き、図の右向きにして停止させる。
0度=図の右、90度=図の上、180度=図の左です。
  python3 start_mat_navigation.py --initial-mat B02 --yaw-deg 0 --initial-position-verified
細かい座標を使う場合：
  python3 start_mat_navigation.py --initial-xy 0.6 0.6 --yaw-deg 0 --initial-position-verified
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
目的地を繰り返し入力する場合：
  python3 mat_navigate.py --live --map-verified
入力例：G14、G14へ移動して、停止、終了。
--map-verifiedは原点・向き・マット実寸と実機表示が一致すると確認した場合だけ指定します。
GO2へのMove変換は自動起動します。実機走行はこのPCでは未検証です。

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
機体を持ち上げる・位置情報をリセットする・通信が途切れるなどした場合は、停止して初期位置を設定し直します。
小さい誤差の蓄積は自動検出できません。絶対位置の精度が必要な場合は別の位置補正が必要です。
障害物をLiDARで検出できること、センサーの視野・高さ・座標変換が実際の環境に合うことが前提です。

このフォルダーはマット地図専用の実行用一式です。旧B4102地図、地図生成用コード、テスト、ログは含めていません。
GitHubにはこのフォルダーの中身を、サブフォルダー構成を保ったまま追加してください。
実行の窓口はmat_navigate.pyとstart_mat_navigation.pyです。navigate.pyなどは内部で使用する補助プログラムです。
start_scan.pyとsport_odometry.pyは、開発用PCに該当するデータ配信がない場合だけ使う補助プログラムです。
