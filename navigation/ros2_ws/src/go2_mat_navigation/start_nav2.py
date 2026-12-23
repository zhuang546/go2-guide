#!/usr/bin/env python3
"""Start Humble's installed Nav2 with this map and conservative Go2 parameters."""
import argparse
import json
import math
import os
from pathlib import Path
import tempfile

from motion_guard import MAX_LINEAR_MPS, MAX_YAW_RAD_S, MIN_TURN_RAD_S

YAW_GOAL_TOLERANCE = 3.14  # 向きは見ない（±πで常に満たす）
# これより遠いLiDARの点はcostmapに入れない。遠い点ほど床の誤検出や経路に関係しない物が増え、
# 遠回りや「経路なし」の原因になる（2026-12-16実機：空の地図で直線7.2 mの行き先に11.2 mの経路が出て、
# その後「経路なし」が続いた）。0.6 m/sで約6秒先まで見えれば、避ける経路の計算には足りる。
OBSTACLE_RANGE_M = 4.0


def configure(params, scan_topic, odom_topic, radius, resolution=.1, blank_map=False,
              max_linear=MAX_LINEAR_MPS, progress_timeout=15.0, live_obstacles=True):
    # Keep installed BT plugin lists and Humble-specific defaults instead of guessing them.
    amcl = params['amcl']['ros__parameters']
    amcl.update(use_sim_time=False, base_frame_id='base_link', odom_frame_id='odom', global_frame_id='map',
                scan_topic=scan_topic, update_min_d=.05, update_min_a=.05, set_initial_pose=False)
    navigator = params['bt_navigator']['ros__parameters']
    # 起動時にbt_navigatorがplanner等のactionを探す待ち時間[ms]。既定1000では2コアのVMで間に合わず、
    # Nav2の起動全体が中止されて走行が始まらなかった（2026-12-09実機）。
    navigator.update(use_sim_time=False, global_frame='map', robot_base_frame='base_link', odom_topic=odom_topic,
                     wait_for_service_timeout=10000)
    controller = params['controller_server']['ros__parameters']
    controller.update(use_sim_time=False, controller_frequency=10.0, odom_topic=odom_topic,
                      min_x_velocity_threshold=.001, min_y_velocity_threshold=.001)
    controller['progress_checker'].update(required_movement_radius=.1, movement_time_allowance=progress_timeout)
    goal_xy_tolerance = .15
    # 到着は位置だけで判定する。マットのゴールの向きに合わせる旋回で到着できなかった（2026-12-09実機）。
    for name in controller['goal_checker_plugins']:
        controller[name].update(xy_goal_tolerance=goal_xy_tolerance, yaw_goal_tolerance=YAW_GOAL_TOLERANCE)
    dwb = controller['FollowPath']
    dwb.update(min_vel_x=0.0, max_vel_x=max_linear, max_vel_y=0.0, min_vel_y=0.0, max_speed_xy=max_linear,
               max_vel_theta=MAX_YAW_RAD_S, acc_lim_x=.3, decel_lim_x=-.3, acc_lim_y=0.0, decel_lim_y=0.0,
               acc_lim_theta=1.0, decel_lim_theta=-1.0, trans_stopped_velocity=.03, xy_goal_tolerance=goal_xy_tolerance,
               # map→odomはGO2のオドメトリ時刻で出るので、PCとの時計差・遅延（実機で約0.3秒）を許容する。
               transform_tolerance=.5)
    for key in ('local_costmap', 'global_costmap'):
        costmap = params[key][key]['ros__parameters']
        costmap.update(use_sim_time=False, robot_base_frame='base_link', robot_radius=radius,
                       resolution=resolution, track_unknown_space=True, transform_tolerance=.5)
        costmap.pop('footprint', None)
        if key == 'local_costmap':
            # DWBは軌道（速度×sim_time）がlocal costmapの外に出ると不正として捨てる（"Trajectory Goes Off Grid"）。
            # 既定の3 m四方では約0.88 m/sを超える直進軌道が全て捨てられるので、巡航速度の軌道が収まる大きさにする。
            reach = max_linear * float(dwb.get('sim_time', 1.7)) + .3
            size = max(float(costmap.get('width', 3)), 2 * math.ceil(reach))
            costmap.update(width=int(size), height=int(size))
        if 'inflation_layer' in costmap:
            costmap['inflation_layer'].update(inflation_radius=max(radius + .2, .55), cost_scaling_factor=3.0)
        # Humble defaults the scan source's height ceiling to 0 m; base_link is above the floor.
        costmap['obstacle_layer'] = dict(plugin='nav2_costmap_2d::ObstacleLayer', enabled=True,
            observation_sources='scan', scan=dict(topic=scan_topic, data_type='LaserScan',
                max_obstacle_height=2.0, observation_persistence=.3,
                marking=True, clearing=True, obstacle_max_range=OBSTACLE_RANGE_M,
                raytrace_max_range=OBSTACLE_RANGE_M + 1.0,
                obstacle_min_range=.1, raytrace_min_range=.1, inf_is_valid=True))
        # live_obstacles=False（GO2_NAV_LIVE_OBSTACLES=0）ではLiDARの障害物をcostmapに入れない。
        # Nav2は地図どおりに進み、障害物は避けない（perception.yamlのperson_stopがtrueなら、人の前では止まる）。
        costmap['plugins'] = ((['static_layer'] if key == 'global_costmap' or blank_map else [])
                              + (['obstacle_layer'] if live_obstacles else []) + ['inflation_layer'])
        if blank_map:
            costmap['static_layer'] = dict(plugin='nav2_costmap_2d::StaticLayer', map_topic='/map',
                map_subscribe_transient_local=True, subscribe_to_updates=False)
            costmap.update(update_frequency=5., publish_frequency=2.)
    planner = params['planner_server']['ros__parameters']
    for name in planner['planner_plugins']:
        planner[name]['allow_unknown'] = False
        # Humble's NavFn supports cost-aware A*; preserve the installed plugin identifier.
        if 'NavfnPlanner' in planner[name].get('plugin', ''):
            planner[name]['use_astar'] = True
    smoother = params['velocity_smoother']['ros__parameters']
    smoother.update(max_velocity=[max_linear, 0.0, MAX_YAW_RAD_S], min_velocity=[0.0, 0.0, -MAX_YAW_RAD_S],
                    max_accel=[.3, 0.0, 1.0], max_decel=[-.3, 0.0, -1.0], velocity_timeout=.3,
                    odom_topic=odom_topic, feedback='OPEN_LOOP')
    behaviors = params['behavior_server']['ros__parameters']
    behaviors.update(robot_base_frame='base_link', max_rotational_vel=MAX_YAW_RAD_S, min_rotational_vel=MIN_TURN_RAD_S)
    # Disable default backing-up recovery: this configuration has no reverse velocity.
    # The supplied BT uses clear-costmap + wait instead of backup/spin recovery.
    for node in params.values():
        if isinstance(node, dict) and isinstance(node.get('ros__parameters'), dict):
            node['ros__parameters']['use_sim_time'] = False
    return params


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scan-topic', default='/scan')
    parser.add_argument('--odom-topic', default='/odom')
    parser.add_argument('--config', default=str(Path(__file__).parent / 'config' / 'destinations.json'))
    parser.add_argument('--print-only', action='store_true')
    parser.add_argument('--progress-timeout', type=float, default=15.0,
                        help='この秒数進まなければNav2が中止する（人の通過待ちを使う場合は長くする）')
    args = parser.parse_args()
    if not 5. <= args.progress_timeout <= 120.:
        parser.error('--progress-timeoutは5〜120秒にしてください')
    import yaml
    from ament_index_python.packages import get_package_share_directory
    root = Path(__file__).resolve().parent
    config_path = Path(args.config).resolve()
    config = json.loads(config_path.read_text(encoding='utf8'))
    installed = Path(get_package_share_directory('nav2_bringup')) / 'params' / 'nav2_params.yaml'
    blank_map = config.get('localization_mode') == 'initial_pose_odometry'
    params = configure(yaml.safe_load(installed.read_text()), args.scan_topic, args.odom_topic,
                       float(config['robot_radius_plus_margin']), float(config['map']['resolution']), blank_map=blank_map,
                       progress_timeout=args.progress_timeout,
                       live_obstacles=os.environ.get('GO2_NAV_LIVE_OBSTACLES', '1') != '0')
    params['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml'] = str(root / 'config' / ('navigate_mat.xml' if blank_map else 'navigate.xml'))
    if args.print_only:
        print(yaml.safe_dump(params, allow_unicode=True))
        return
    with tempfile.NamedTemporaryFile(mode='w', suffix='.yaml', delete=False, encoding='utf8') as stream:
        yaml.safe_dump(params, stream, allow_unicode=True)
        runtime = stream.name
    metadata = config['map']
    map_data = dict(image=str((config_path.parent / metadata['image']).resolve()), mode='trinary',
                    resolution=metadata['resolution'], origin=metadata['origin'], negate=metadata.get('negate', 0),
                    free_thresh=metadata['free_thresh'], occupied_thresh=metadata['occupied_thresh'])
    with tempfile.NamedTemporaryFile(mode='w', suffix='.yaml', delete=False, encoding='utf8') as stream:
        yaml.safe_dump(map_data, stream)
        runtime_map = stream.name
    command = launch_command(root, runtime_map, runtime, blank_map)
    print('Starting Nav2 with map:', map_data['image'], flush=True)
    os.execvp(command[0], command)


def launch_command(root, runtime_map, runtime, blank_map):
    if blank_map:
        return ['ros2', 'launch', str(root / 'mat_navigation.launch.py'), 'map:=' + runtime_map, 'params_file:=' + runtime]
    return ['ros2', 'launch', 'nav2_bringup', 'bringup_launch.py', 'use_sim_time:=false',
            'use_composition:=False', 'autostart:=true', 'map:=' + runtime_map, 'params_file:=' + runtime]


if __name__ == '__main__':
    main()
