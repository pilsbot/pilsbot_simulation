"""SPIKE pilsbot_simulation#19: replay a recorded sim drive through the relay (new seed),
navsat_transform_node and one robot_localization EKF in map; eval.py scores it against GT.

ros2 launch replay.launch.py bag:=... out:=... [seed:=1 imu:=true vy:=false yaw0:=0
  yaw0_var:=10.0 vx_var:=4e-4 vy_var:=1e-4 wz_var:=1e-4 rate:=3.0 smooth:=true]
"""
import math
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, \
    RegisterEventHandler, EmitEvent, TimerAction
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.abspath(__file__))
ARGS = {'bag': '', 'out': '', 'seed': '1', 'imu': 'true', 'vy': 'false', 'yaw0': '0.0',
        'yaw0_var': '10.0', 'vx_var': '4e-4', 'vy_var': '1e-4', 'wz_var': '1e-4', 'rate': '3.0',
        'smooth': 'true', 'q_xy': '0.01', 'q_yaw': '1e-4', 'q_v': '0.025', 'q_wz': '0.02', 'imu_wz_var': '', 'start': '0.0', 'mode': 'replay', 'fix': 'relay', 'init': '0'}

# URDF placeholders (pilsbot_description spike/m3): base_link 0.125 above base_footprint.
STATIC = [('base_footprint', 'base_link', [0, 0, 0.125]),
          ('base_link', 'gps', [0.30, 0, 0.40]),
          ('base_link', 'imu_link', [0.05, 0, 0.10])]


def setup(context):
    a = {k: LaunchConfiguration(k).perform(context) for k in ARGS}
    b = lambda k: a[k] == 'true'
    f = lambda k: float(a[k])
    sim = {'use_sim_time': True}
    nodes = []
    live = a['mode'] == 'live'
    odom_in, odom_out = ('/odom', '/odom_ekf') if live else ('/odom_raw', '/odom')
    if not live:
        topics = ['/clock', '/odom', '/gz/navsat', '/gz/imu', '/gt/pose'] + (['/fix'] if a['fix'] == 'recorded' else [])
        play = ExecuteProcess(cmd=['ros2', 'bag', 'play', a['bag'], '-r', a['rate'], '--start-offset', a['start'],
                                   '--topics', *topics, '--remap', '/odom:=/odom_raw'], output='screen')
        nodes.append(TimerAction(period=4.0, actions=[play]))
        nodes.append(RegisterEventHandler(OnProcessExit(target_action=play,
                                                        on_exit=[EmitEvent(event=Shutdown())])))
    for parent, child, xyz in ([] if live else STATIC):
        nodes.append(Node(package='tf2_ros', executable='static_transform_publisher',
                          arguments=['--x', str(xyz[0]), '--y', str(xyz[1]), '--z', str(xyz[2]),
                                     '--frame-id', parent, '--child-frame-id', child],
                          parameters=[sim]))
    relay_params = {**sim, 'seed': int(a['seed'])}
    if a['imu_wz_var']:
        relay_params['imu.gyro_variance'] = float(a['imu_wz_var'])
    if not live and a['fix'] == 'relay':
        nodes.append(Node(package='pilsbot_simulation', executable='gnss_imu_relay.py',
                          parameters=[relay_params], output='screen'))
    elif not live:  # recorded /fix; the IMU still from the relay's model, without its /fix
        nodes.append(Node(package='pilsbot_simulation', executable='gnss_imu_relay.py',
                          parameters=[relay_params], output='screen', remappings=[('/fix', '/fix_unused')]))
    nodes.append(Node(executable=os.path.join(HERE, 'odom_cov.py'), package=None,
                      parameters=[{**sim, 'vx_var': f('vx_var'), 'vy_var': f('vy_var'),
                                   'wz_var': f('wz_var'), 'in': odom_in, 'out': odom_out,
                                   'tf': not live}]))
    nodes.append(Node(package='robot_localization', executable='navsat_transform_node',
                      name='navsat_transform', output='screen',
                      parameters=[{**sim, 'frequency': 30.0, 'delay': 0.0,
                                   'magnetic_declination_radians': 0.0, 'yaw_offset': 0.0,
                                   'zero_altitude': True, 'broadcast_cartesian_transform': False,
                                   'publish_filtered_gps': True, 'use_odometry_yaw': False,
                                   'wait_for_datum': True, 'datum': [53.0758, 8.8072, 0.0]}],
                      remappings=[('gps/fix', '/fix'), ('odometry/filtered', '/odometry/filtered'),
                                  ('odometry/gps', '/odometry/gps'), ('gps/filtered', '/gps/filtered')]))
    F, T = False, True
    cfg_odom = [F, F, F, F, F, F, T, b('vy'), F, F, F, T, F, F, F]
    cfg_imu = [F] * 11 + [T, F, F, F]
    cfg_gps = [T, T, F] + [F] * 12
    init_cov = [0.0] * 15
    init_cov[0] = init_cov[1] = 1e4
    init_cov[5] = f('yaw0_var')
    for i in (2, 3, 4, 8, 9, 10, 13, 14):
        init_cov[i] = 1e-9
    for i in (6, 7, 11, 12):
        init_cov[i] = 1.0
    ic = [0.0] * 225
    for i, v in enumerate(init_cov):
        ic[i * 16] = v
    q = [0.05, 0.05, 0.06, 0.03, 0.03, 0.06, 0.025, 0.025, 0.04, 0.01, 0.01, 0.02, 0.01, 0.01, 0.015]
    q[0] = q[1] = f('q_xy')
    q[5] = f('q_yaw')
    q[6] = q[7] = f('q_v')
    q[11] = f('q_wz')
    pq = [0.0] * 225
    for i, v in enumerate(q):
        pq[i * 16] = v
    state = [0.0] * 15
    state[5] = math.radians(f('yaw0'))
    ekf = {**sim, 'frequency': 30.0, 'sensor_timeout': 0.1, 'two_d_mode': True,
           'publish_tf': True, 'map_frame': 'map', 'odom_frame': 'odom',
           'base_link_frame': 'base_footprint', 'world_frame': 'map',
           'smooth_lagged_data': b('smooth'), 'history_length': 2.0 if b('smooth') else 0.0,
           'initial_state': state, 'initial_estimate_covariance': ic, 'process_noise_covariance': pq,
           'odom0': odom_out, 'odom0_config': cfg_odom, 'odom0_queue_size': 20,
           'odom1': '/odometry/gps', 'odom1_config': cfg_gps, 'odom1_queue_size': 5}
    if b('imu'):
        ekf.update({'imu0': '/imu/data', 'imu0_config': cfg_imu, 'imu0_queue_size': 50,
                    'imu0_remove_gravitational_acceleration': False})
    nodes.append(Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
                      output='screen', parameters=[ekf]))
    if f('init') > 0:
        nodes.append(Node(executable=os.path.join(HERE, 'heading_init.py'), package=None, output='screen',
                          parameters=[{**sim, 'distance': f('init')}]))
    nodes.append(Node(executable=os.path.join(HERE, 'eval.py'), package=None, output='screen',
                      parameters=[{**sim, 'out': a['out']}]))
    return nodes


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in ARGS.items()]
                             + [OpaqueFunction(function=setup)])
