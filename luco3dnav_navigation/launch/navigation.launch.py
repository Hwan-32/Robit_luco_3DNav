"""Nav2: 저장된 지도 위에서 목표 지점까지 자율 주행. 위치 추정은 luco3dnav_bringup localization.launch.py (3D) 를 그대로 씀.

  로봇 PC (luco_net.sh source, 조이스틱 노드가 같은 cmd_vel 을 0 으로 계속 덮으므로 with_joy:=false):
    ros2 launch luco_bringup luco.launch.py with_joy:=false     (= bringup_luco, 바퀴 감시 drive_guard 포함)
    ros2 launch luco3dnav_navigation navigation.launch.py wheel_odom:=true use_description:=false use_static_tf:=false use_rviz:=false
  개발 PC (luco_net.sh source): RViz 만
    ros2 launch luco3dnav_navigation navigation.launch.py rviz_only:=true
    -> "2D Goal Pose" 로 목표 찍기 (시작 위치는 global_localize 가 스스로 찾음, 못 찾으면 "2D Pose Estimate")

  bag 시험 (로봇은 안 움직이지만 경로 계획·costmap·속도 명령 확인): use_sensors:=false + ros2 bag play <bag> --clock
  localization:=none : 위치 추정 없이 (map -> odom TF 를 다른 곳에서 줄 때, 시뮬레이션 등)
  controller:=mppi|rpp      주행 컨트롤러 (params/controllers/, 기본 mppi). 주파수도 파일마다 따로 (rpp 20 Hz, mppi 10 Hz)
  planner:=lattice|smac2d   전역 경로 플래너 (params/planners/, 기본 lattice)
  localizer:=false          localizer + global_localize 는 안 띄움 (bringup 이 늘 켜 둔 것을 씀, 미션 노드가 띄울 때)
  도착 접근용 Graceful 컨트롤러는 항상 같이 로드됨 (nav2.yaml, 미션 노드가 /follow_path 로 부름)

구성: [localization.launch.py: 센서 + TF + FAST-LIO + localizer + global_localize] + map_server(map_yaml -> /map)
      + Nav2 (planner, controller(Regulated Pure Pursuit), smoother, behavior, bt_navigator, waypoint_follower, velocity_smoother,
              collision_monitor -> cmd_vel_out (기본 /drive_guard/cmd_vel -> luco_drive_guard -> /diff_drive_controller/cmd_vel)) + RViz
경로 계획용 2D 지도: map_yaml (기본: 기준 지도 폴더 maps/nav 의 grid_points2.yaml, 없으면 grid.yaml)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile, ParameterValue
from nav2_common.launch import RewrittenYaml

NAV_NODES = ['controller_server', 'smoother_server', 'planner_server', 'behavior_server',
             'velocity_smoother', 'collision_monitor', 'bt_navigator', 'waypoint_follower']


def default_map_dir():
    try:
        from luco3dnav_mapping.set_nav_map import default_nav_dir
        return default_nav_dir()
    except Exception:  # noqa: BLE001
        return os.path.abspath('maps/nav')


def nodes(context):
    lc = lambda k: LaunchConfiguration(k).perform(context)  # noqa: E731
    if lc('rviz_only').lower() == 'true':
        return []
    map_dir = os.path.abspath(os.path.expanduser(lc('map') or default_map_dir()))
    map_yaml = lc('map_yaml')
    if not map_yaml:
        for name in ('grid_points2.yaml', 'grid.yaml'):
            if os.path.isfile(os.path.join(map_dir, name)):
                map_yaml = os.path.join(map_dir, name)
                break
    map_yaml = os.path.abspath(os.path.expanduser(map_yaml or ''))
    if not os.path.isfile(map_yaml):
        raise RuntimeError(f'경로 계획용 2D 지도 없음: {map_yaml or map_dir} (map_yaml:=<yaml>)')
    odom_frame = 'odom' if lc('wheel_odom').lower() == 'true' else 'lio_world'
    if lc('localization').lower() == 'none':
        odom_frame = lc('odom_frame') or 'odom'
    use_sim_time = lc('use_sim_time').lower() == 'true'
    print(f'[navigation] 지도 {map_yaml}, 로컬 프레임 {odom_frame}, use_sim_time {use_sim_time}')

    params = ParameterFile(RewrittenYaml(
        source_file=lc('params_file'), root_key='', convert_types=True,
        param_rewrites={
            'local_costmap.local_costmap.ros__parameters.global_frame': odom_frame,
            'behavior_server.ros__parameters.local_frame': odom_frame,
            'collision_monitor.ros__parameters.odom_frame_id': odom_frame,
            'collision_monitor.ros__parameters.cmd_vel_out_topic': lc('cmd_vel_out'),
        }), allow_substs=True)
    sim = {'use_sim_time': use_sim_time}       # 노드마다 직접 (yaml 에 키가 없어 RewrittenYaml 로는 안 들어감)
    to_nav = [('cmd_vel', 'cmd_vel_nav')]
    # 주행 컨트롤러 / 전역 플래너: 공통 nav2.yaml 위에 params/controllers/<이름>.yaml, params/planners/<이름>.yaml 을 덮어씀
    share = get_package_share_directory('luco3dnav_navigation')
    extra = {}
    for kind, folder in (('controller', 'controllers'), ('planner', 'planners')):
        name = lc(kind)
        path = os.path.join(share, 'params', folder, f'{name}.yaml')
        if not os.path.isfile(path):
            choices = sorted(f[:-5] for f in os.listdir(os.path.join(share, 'params', folder)) if f.endswith('.yaml'))
            raise RuntimeError(f'{kind}:={name} 없음 (고를 수 있는 것: {", ".join(choices)})')
        extra[kind] = ParameterFile(path, allow_substs=True)
    print(f"[navigation] 컨트롤러 {lc('controller')}, 플래너 {lc('planner')}")
    out = [
        # 정면 = 카메라 쪽: 수동 조작(/front/cmd_vel)과 GUI 표시용. Nav2 는 라이다 쪽을 앞세워 달림
        Node(package='luco3dnav_navigation', executable='front_drive.py', name='front_drive', output='screen',
             parameters=[sim, {'cmd_out': lc('cmd_vel_out')}], condition=IfCondition(lc('front_drive'))),
        # 로봇 몸체(외곽+0.2 m) 상자 안 점 제거 -> /fastlio2/body_cloud_nav (costmap, collision_monitor 입력)
        Node(package='luco3dnav_navigation', executable='body_filter.py', name='body_filter', output='screen',
             parameters=[sim]),
        # GUI(luco_monitor) 표시용: 따로 프로세스. WiFi 전송이 막혀도 Nav2 용 body_cloud_nav 는 안 늦어짐 (body_filter.py 설명)
        Node(package='luco3dnav_navigation', executable='body_filter.py', name='gui_cloud', output='screen',
             parameters=[sim, {'input': '/fastlio2/body_cloud_nav', 'output': '/fastlio2/gui_cloud',
                               'box': False, 'max_rate': 2.0, 'stride': 2,
                               'level': False}]),   # 입력이 이미 보정된 body_cloud_nav
        Node(package='nav2_map_server', executable='map_server', name='map_server', output='screen',
             parameters=[params, sim, {'yaml_filename': map_yaml}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_map',
             output='screen', parameters=[sim, {'autostart': True, 'node_names': ['map_server']}]),
        Node(package='nav2_controller', executable='controller_server', output='screen',
             parameters=[params, extra['controller'], sim], remappings=to_nav),
        Node(package='nav2_smoother', executable='smoother_server', output='screen', parameters=[params, sim]),
        Node(package='nav2_planner', executable='planner_server', output='screen',
             parameters=[params, extra['planner'], sim]),
        Node(package='nav2_behaviors', executable='behavior_server', output='screen',
             parameters=[params, sim], remappings=to_nav),
        Node(package='nav2_velocity_smoother', executable='velocity_smoother', output='screen',
             parameters=[params, sim], remappings=to_nav),
        Node(package='nav2_collision_monitor', executable='collision_monitor', output='screen', parameters=[params, sim]),
        Node(package='nav2_bt_navigator', executable='bt_navigator', output='screen', parameters=[params, sim]),
        Node(package='nav2_waypoint_follower', executable='waypoint_follower', output='screen', parameters=[params, sim]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_navigation',
             output='screen', parameters=[sim, {'autostart': True, 'node_names': NAV_NODES}]),
    ]
    return out


def generate_launch_description():
    share = get_package_share_directory('luco3dnav_navigation')
    bringup = get_package_share_directory('luco3dnav_bringup')
    passthrough = ['map', 'use_sensors', 'use_sim_time', 'wheel_odom', 'use_description', 'use_static_tf',
                   'imu_port', 'localizer']
    not_rviz_only = UnlessCondition(LaunchConfiguration('rviz_only'))
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value='', description='기준 지도 폴더 (기본: maps/nav)'),
        DeclareLaunchArgument('map_yaml', default_value='',
                              description='경로 계획용 2D 지도 (기본: <map>/grid_points2.yaml, 없으면 grid.yaml)'),
        DeclareLaunchArgument('localization', default_value='3d',
                              description='3d: localization.launch.py 같이 실행 / none: map->odom 을 다른 곳에서 줌'),
        DeclareLaunchArgument('odom_frame', default_value='odom', description='localization:=none 일 때 로컬 프레임'),
        DeclareLaunchArgument('params_file', default_value=os.path.join(share, 'params', 'nav2.yaml'),
                              description='공통 Nav2 설정 (컨트롤러/플래너는 아래 두 인자로 따로)'),
        DeclareLaunchArgument('controller', default_value='mppi',
                              description='주행 컨트롤러: params/controllers/<이름>.yaml (mppi | rpp)'),
        DeclareLaunchArgument('planner', default_value='lattice',
                              description='전역 경로 플래너: params/planners/<이름>.yaml (lattice | smac2d)'),
        DeclareLaunchArgument('cmd_vel_out', default_value='/drive_guard/cmd_vel',
                              description='최종 속도 명령 토픽. 기본은 바퀴 감시 노드(luco_drive_guard) 입력, '
                                          '감시 없이: /diff_drive_controller/cmd_vel'),
        DeclareLaunchArgument('use_sensors', default_value='true'),
        DeclareLaunchArgument('use_sim_time', default_value=PythonExpression(
            ["'false' if '", LaunchConfiguration('use_sensors'), "' == 'true' else 'true'"]),
                              description='bag 재생 시 true (use_sensors:=false 면 자동으로 true)'),
        DeclareLaunchArgument('wheel_odom', default_value='false',
                              description='true: 로봇(luco_bringup 휠 odom). 로컬 프레임 odom, 아니면 lio_world'),
        DeclareLaunchArgument('use_description', default_value='true'),
        DeclareLaunchArgument('use_static_tf', default_value='true'),
        DeclareLaunchArgument('imu_port', default_value='/dev/ebimu'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('front_drive', default_value='true',
                              description='false: front_drive 를 따로 켜 둔 경우 (bringup_luco nav_on_demand, 미션 노드가 이 launch 를 띄울 때)'),
        DeclareLaunchArgument('localizer', default_value='true',
                              description='false: localizer + global_localize 를 따로 켜 둔 경우 (bringup_luco nav_on_demand)'),
        DeclareLaunchArgument('rviz_only', default_value='false', description='true: RViz 만 (개발 PC 원격 보기)'),

        GroupAction(condition=not_rviz_only, actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(bringup, 'launch', 'localization.launch.py')),
                condition=IfCondition(PythonExpression(["'", LaunchConfiguration('localization'), "' == '3d'"])),
                launch_arguments={**{k: LaunchConfiguration(k) for k in passthrough},
                                  'use_map_server': 'false', 'use_rviz': 'false'}.items()),
        ]),
        OpaqueFunction(function=nodes),
        Node(package='rviz2', executable='rviz2', name='rviz2', output='log',
             arguments=['-d', os.path.join(share, 'rviz', 'navigation.rviz')],
             parameters=[{'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}],
             condition=IfCondition(PythonExpression(["'", LaunchConfiguration('use_rviz'), "' == 'true' or '",
                                                     LaunchConfiguration('rviz_only'), "' == 'true'"]))),
    ])
