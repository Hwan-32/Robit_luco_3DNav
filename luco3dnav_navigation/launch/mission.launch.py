"""미션: 위치추정 -> 미리 정한 목표(params/mission_goals.yaml)로 이동.

  로봇에서는 bringup_luco 가 wait_start:=true 로 같이 켬 -> GUI(luco_monitor)의 START 로 출발. 아래는 따로 켤 때
  (bringup 을 with_mission:=false 로. 미션 노드가 이미 있으면 에러로 멈춤: 두 개면 취소가 엉뚱한 쪽으로 갈 수 있음).

  로봇 PC (luco_net.sh source, bringup_luco 실행 중):
    ros2 launch luco3dnav_navigation mission.launch.py
    ros2 launch luco3dnav_navigation mission.launch.py goals_file:=<yaml>
  진행 상황: ros2 topic echo /mission/status   (localizing -> waiting_nav -> navigating i/n -> succeeded | failed: ..)
  중간 정지: ros2 service call /mission/cancel std_srvs/srv/Trigger

with_nav:=auto (기본): Nav2(bt_navigator)가 이미 떠 있으면(bringup_luco 기본 with_nav:=true) 미션 노드만,
                       없으면 navigation.launch.py(위치추정 + Nav2)도 같이 띄움. true/false 로 강제.
  스택을 같이 띄워야 하는데 Nav2/위치추정/센서 노드가 하나라도 이미 있으면 에러로 멈춤 (true 로 강제해도).
  두 벌이 뜨면 controller_server 가 목표를 거부하고 IMU 시리얼 포트도 겹침 (2026-12-09 bag). false 는 검사 안 함.
nav_on_demand:=true (bringup_luco 기본): 위치추정(FAST-LIO + localizer + global_localize)은 이 launch 가 처음부터 늘 켜 두고,
  Nav2 만 미션 노드가 출발할 때 띄우고 끝나면 끔 (2026-12-18).
  - 예전(2026-12-16)엔 위치추정도 출발 때 켰는데, 매번 FAST-LIO 를 새로 켜고 위치를 다시 찾느라 출발까지 약 9 초 걸렸음
    (로봇 로그). 늘 켜 두면 처음 한 번만 찾고, 출발 때는 Nav2 만 기다림. localizer CPU 는 35 -> 9 % 로 줄였음.
  - 센서 드라이버, 로봇 모델/TF, front_drive 는 bringup 이 줌 (use_sensors:=false). with_nav 는 안 봄.
  - FAST-LIO 가 죽었다 다시 뜨면 localizer / global_localize 가 알아채고 위치를 다시 찾음 (lio_timeout).
wait_start:=true : 미리 띄워 두고 /mission/start (std_srvs/Trigger) 호출 때 출발. 끝난 뒤 다시 호출하면 다시 출발.
victim_params:=<yaml> : VICTIM 단계 (목표 다 돈 뒤 원점 -> 팔로 둘러보며 victim box 찾기 -> 정면 접근) 설정.
  기본 params/victim_search.yaml (victim.enable). victim_detector:=false 면 검출 노드를 안 띄움.
controller:=rpp|mppi, planner:=smac2d|lattice : Nav2 주행 컨트롤러 / 전역 플래너 처음 값 (navigation.launch.py 와 같음).
  nav_on_demand 면 GUI 가 /mission/controller, /mission/planner (std_msgs/String) 로 바꿀 수 있음 (다음 출발부터)
"""
import glob
import os
import time
from collections import Counter

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


# navigation.launch.py 가 띄우는 노드 중 두 벌이면 안 되는 것
STACK_NODES = {'bt_navigator', 'controller_server', 'planner_server', 'behavior_server', 'map_server',
               'lifecycle_manager_navigation', 'lifecycle_manager_map', 'lio_node', 'localizer_node', 'global_localize'}
SENSOR_NODES = {'ebimu_imu_node', 'velodyne_driver_node'}


def local_procs(names):
    """이 PC 에서 돌고 있는 실행 파일 중 names 에 있는 것 {이름: 개수} (/proc 없는 맥에서는 빈 값)"""
    found = Counter()
    for path in glob.glob('/proc/[0-9]*/cmdline'):
        try:
            with open(path, 'rb') as f:
                args = f.read().decode(errors='replace').split('\0')
        except OSError:         # 그 사이 끝난 프로세스
            continue
        # 파이썬 노드는 [python3, .../ebimu_imu_node, ...]
        hit = next((os.path.basename(a) for a in args[:2] if os.path.basename(a) in names), None)
        if hit:
            found[hit] += 1
    return dict(found)


def running_nodes(names, wait=8.0):
    """names 중 이미 떠 있는 것 {이름: 개수}. 이 PC 프로세스를 먼저 보고, 없으면 DDS 그래프(다른 PC)를 최대 wait 초 탐색.
    DDS 만 보면 안 됨: 로봇 luco_net 설정에서 탐색이 6초 넘게 걸리기도 해서 떠 있는 Nav2 를 놓쳤음 (2026-12-09)"""
    local = local_procs(names)
    if local:
        return local
    import rclpy
    ctx = rclpy.Context()
    rclpy.init(context=ctx)
    try:
        node = rclpy.create_node('mission_launch_probe', context=ctx)
        end = time.time() + wait
        found = Counter()
        seen_nav = False
        while time.time() < end:
            found = Counter(n for n, _ in node.get_node_names_and_namespaces() if n in names)
            if found['bt_navigator'] and not seen_nav:
                seen_nav = True
                end = min(end, time.time() + 1.0)
            time.sleep(0.2)
        return {n: c for n, c in found.items() if c}
    finally:
        rclpy.shutdown(context=ctx)


def need_nav(mode, use_sensors):
    """navigation.launch.py 를 같이 띄울지. 띄우면 두 벌이 되는 상황이면 RuntimeError"""
    if mode not in ('auto', 'true', 'false'):
        raise RuntimeError(f'with_nav 는 auto | true | false: {mode}')
    if mode == 'false':
        return False
    found = running_nodes(STACK_NODES | (SENSOR_NODES if use_sensors else set()))
    listing = ', '.join(f'{n} x{c}' if c > 1 else n for n, c in sorted(found.items()))
    if any(c > 1 for c in found.values()):
        raise RuntimeError(f'[mission] 같은 노드가 이미 두 벌 떠 있음: {listing}. 하나를 끄고 다시 실행')
    if mode == 'auto' and 'bt_navigator' in found:
        print('[mission] Nav2 이미 실행 중 -> 미션 노드만')
        return False
    if found:
        raise RuntimeError(f'[mission] 이미 떠 있는 노드가 있어 위치추정 + Nav2 를 또 띄우지 않음: {listing}. '
                           '떠 있는 스택을 쓰려면 with_nav:=false, 새로 띄우려면 그 노드들을 먼저 끌 것')
    print('[mission] Nav2 없음 -> 위치추정 + Nav2 같이 띄움')
    return True


def nodes(context):
    lc = lambda k: LaunchConfiguration(k).perform(context)  # noqa: E731
    share = get_package_share_directory('luco3dnav_navigation')
    out = []
    if local_procs({'mission.py'}):
        raise RuntimeError('[mission] 미션 노드가 이미 떠 있음 (bringup_luco). GUI 의 START 또는 /mission/start 로 출발')
    on_demand = lc('nav_on_demand').lower() == 'true'
    stack_cmd = ['']
    if on_demand:
        # 미션 노드가 출발할 때 실행. 센서/front_drive/로봇 모델은 bringup 이 줌 -> use_sim_time 은 직접 false
        # 빈 값(map:=)은 ros2 launch 가 "malformed launch argument" 로 바로 끝남 -> 값 있을 때만
        # Nav2 만 (위치추정은 아래에서 늘 켜 둠: localization:=none)
        odom_frame = 'odom' if lc('wheel_odom').lower() == 'true' else 'lio_world'
        stack_cmd = ['ros2', 'launch', 'luco3dnav_navigation', 'navigation.launch.py',
                     *([f"map:={lc('map')}"] if lc('map') else []), 'localization:=none', f'odom_frame:={odom_frame}',
                     'use_sensors:=false', 'use_sim_time:=false', 'front_drive:=false', 'use_rviz:=false']
        # 위치추정 (FAST-LIO + localizer + global_localize) 은 늘 켜 둠. 센서 드라이버는 bringup 이 줌 -> use_sensors:=false
        sim = 'false' if lc('use_sensors').lower() == 'true' else 'true'
        out.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('luco3dnav_bringup'), 'launch',
                                                       'localization.launch.py')),
            launch_arguments={'map': lc('map'), 'use_sensors': 'false', 'use_sim_time': sim,
                              'wheel_odom': lc('wheel_odom'), 'use_description': lc('use_description'),
                              'use_static_tf': lc('use_static_tf'),
                              'use_map_server': 'false', 'use_rviz': 'false'}.items()))
    elif need_nav(lc('with_nav').lower(), lc('use_sensors').lower() == 'true'):
        out.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'navigation.launch.py')),
            launch_arguments={'map': lc('map'), 'wheel_odom': lc('wheel_odom'), 'use_sensors': lc('use_sensors'),
                              'use_description': lc('use_description'), 'use_static_tf': lc('use_static_tf'),
                              'controller': lc('controller'), 'planner': lc('planner'),
                              'use_rviz': 'false'}.items()))
    goals = os.path.abspath(os.path.expanduser(lc('goals_file') or os.path.join(share, 'params', 'mission_goals.yaml')))
    if not os.path.isfile(goals):
        raise RuntimeError(f'미션 목표 파일 없음: {goals}')
    victim = os.path.abspath(os.path.expanduser(lc('victim_params') or os.path.join(share, 'params',
                                                                                     'victim_search.yaml')))
    if not os.path.isfile(victim):
        raise RuntimeError(f'VICTIM 설정 파일 없음: {victim}')
    sim = {'use_sim_time': lc('use_sensors').lower() != 'true'}
    if lc('victim_detector').lower() == 'true':
        # openvino 가 ~/venvs/vision 에 있으면 그 python 으로 (lucoCV box_pose 와 같은 방식)
        venv = os.path.expanduser('~/venvs/vision/bin/python')
        out.append(Node(package='luco3dnav_navigation', executable='victim_detector.py', name='victim_detector',
                        output='screen', prefix=venv if os.path.exists(venv) else None,
                        parameters=[victim, sim]))
    out.append(Node(package='luco3dnav_navigation', executable='mission.py', name='mission', output='screen',
                    parameters=[victim, {'goals_file': goals,
                                 'wait_start': lc('wait_start').lower() == 'true',
                                 'localize_timeout': float(lc('localize_timeout')),
                                 'goal_retries': int(lc('goal_retries')),
                                 'stack_cmd': stack_cmd,
                                 'stack_idle_stop': float(lc('stack_idle_stop')),
                                 'controller': lc('controller'), 'planner': lc('planner'),
                                 'use_sim_time': lc('use_sensors').lower() != 'true'}]))
    return out


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('goals_file', default_value='',
                              description='목표 yaml (기본: 패키지 params/mission_goals.yaml)'),
        DeclareLaunchArgument('with_nav', default_value='auto', description='auto | true | false'),
        DeclareLaunchArgument('wait_start', default_value='false',
                              description='true: /mission/start 호출 때 출발'),
        DeclareLaunchArgument('localize_timeout', default_value='120.0'),
        DeclareLaunchArgument('goal_retries', default_value='2'),
        DeclareLaunchArgument('nav_on_demand', default_value='false',
                              description='true: 위치추정 + Nav2 를 출발할 때 띄우고 끝나면 끔 (센서는 따로 켜 둘 것)'),
        DeclareLaunchArgument('stack_idle_stop', default_value='300.0',
                              description='nav_on_demand: PRECHECK 만 하고 이 초 동안 다음 요청 없으면 끔'),
        DeclareLaunchArgument('controller', default_value='mppi', description='주행 컨트롤러: mppi | rpp'),
        DeclareLaunchArgument('planner', default_value='smac2d', description='전역 플래너: smac2d | lattice'),
        DeclareLaunchArgument('victim_params', default_value='',
                              description='VICTIM 단계 설정 (기본: 패키지 params/victim_search.yaml, victim.enable 로 켜고 끔)'),
        DeclareLaunchArgument('victim_detector', default_value='true',
                              description='victim box 검출 노드 같이 띄우기 (VICTIM 단계에 필요, 카메라 깊이 켤 것)'),
        # 아래는 with_nav 일 때 navigation.launch.py 로 (기본값 = 로봇에서 bringup_luco 와 같이 쓸 때)
        DeclareLaunchArgument('map', default_value=''),
        DeclareLaunchArgument('wheel_odom', default_value='true'),
        DeclareLaunchArgument('use_description', default_value='false'),
        DeclareLaunchArgument('use_static_tf', default_value='false'),
        DeclareLaunchArgument('use_sensors', default_value='true', description='false: bag 재생 시험'),
        OpaqueFunction(function=nodes),
    ])
