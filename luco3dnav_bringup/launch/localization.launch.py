"""Localization: 기준 지도(maps/nav)를 불러와 시작 위치를 스스로 찾고, 그 지도 위에서 위치 추적. 3D / 2D 두 가지.

  ros2 launch luco3dnav_bringup localization.launch.py                       # mode:=3d (기본), 기준 지도 = maps/nav
  ros2 launch luco3dnav_bringup localization.launch.py mode:=2d              # 2D 지도 + AMCL
  ros2 launch luco3dnav_bringup localization.launch.py mode:=2d map_yaml:=maps/nav/grid_points2.yaml
  로봇(luco_bringup 실행 중): ... wheel_odom:=true use_description:=false use_static_tf:=false use_rviz:=false
  bag 재생: use_sensors:=false (bag 은 --clock 으로)

공통: mapping.launch.py (센서 + TF + FAST-LIO, PGO 없음) + Nav2 map_server (map_yaml -> /map, 전역 경로 계획용) + RViz
mode:=3d  localizer_node (3D map.pcd ICP, TF map -> lio_world) + global_localize (시작 위치를 3D 로 찾아 localizer 에 넘김)
          bag 시험: 시작 위치 6/6, 추적 오차 1~3 cm. 지도에 없는 물체 20개를 넣어도 9 cm 이내.
mode:=2d  cloud_to_scan (body_cloud 0.15~0.8 m -> /scan) + AMCL (2D 지도, TF map -> lio_world)
          + global_localize target:=amcl (시작 위치만 3D map.pcd 로 찾아 /initialpose 로 넘김, init_3d:=false 면 끔)
          bag 시험(점 기반 2D 지도 grid_points2 + config/amcl.yaml): 초기 위치가 있으면 6/6 이 4~20 cm.
          2D 만으로 초기 위치 없이 찾기는 거의 실패 -> init_3d 를 끄면 RViz "2D Pose Estimate" 로 찍어 줄 것.
lio:=false       : 센서 + TF + FAST-LIO 를 안 띄움 (localizer + global_localize 만, bringup 이 늘 켜 둘 때)
localizer:=false : localizer + global_localize 를 안 띄움 (따로 늘 켜 둔 것을 씀, 미션 노드가 띄우는 스택)
기준 지도 정하기: ros2 run luco3dnav_mapping set_nav_map maps/pcd/<이름>
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def nodes(context):
    share = get_package_share_directory('luco3dnav_bringup')
    mode = LaunchConfiguration('mode').perform(context).lower()
    if mode not in ('3d', '2d'):
        raise RuntimeError(f'mode:={mode} -> 3d 또는 2d')
    map_dir = LaunchConfiguration('map').perform(context)
    if not map_dir:
        from luco3dnav_mapping.set_nav_map import default_nav_dir
        map_dir = default_nav_dir()
    map_dir = os.path.abspath(os.path.expanduser(map_dir))
    map_yaml = LaunchConfiguration('map_yaml').perform(context) or os.path.join(map_dir, 'grid.yaml')
    map_yaml = os.path.abspath(os.path.expanduser(map_yaml))
    has_pcd = os.path.isfile(os.path.join(map_dir, 'map.pcd'))
    init_3d = LaunchConfiguration('init_3d').perform(context).lower() == 'true'
    with_localizer = LaunchConfiguration('localizer').perform(context).lower() == 'true'
    if ((mode == '3d' and with_localizer) or init_3d) and not has_pcd:
        raise RuntimeError(f'기준 지도 없음: {map_dir}/map.pcd  (ros2 run luco3dnav_mapping set_nav_map <지도 폴더>)')
    if mode == '2d' and not os.path.isfile(map_yaml):
        raise RuntimeError(f'2D 지도 없음: {map_yaml}')
    sim_time = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}
    print(f'[localization] mode={mode}, 지도 폴더 {map_dir}, 2D 지도 {map_yaml}')

    out = []
    if mode == '3d':
        if with_localizer:
            out += [
                Node(package='localizer', executable='localizer_node', name='localizer_node', namespace='localizer',
                     parameters=[{'config_path': os.path.join(share, 'config', 'localizer.yaml')}, sim_time],
                     output='screen'),
                Node(package='luco3dnav_mapping', executable='global_localize', name='global_localize',
                     parameters=[{'map_dir': map_dir}, sim_time], output='screen'),
            ]
    else:
        out += [
            Node(package='luco3dnav_mapping', executable='cloud_to_scan', name='cloud_to_scan',
                 parameters=[{'min_height': 0.15, 'max_height': 0.8}, sim_time], output='screen'),
            Node(package='nav2_amcl', executable='amcl', name='amcl',
                 parameters=[os.path.join(share, 'config', 'amcl.yaml'), sim_time], output='screen'),
        ]
        if init_3d:
            out.append(Node(package='luco3dnav_mapping', executable='global_localize', name='global_localize',
                            parameters=[{'map_dir': map_dir, 'target': 'amcl'}, sim_time], output='screen'))

    try:
        get_package_share_directory('nav2_map_server')
        have_nav2 = True
    except Exception:  # noqa: BLE001  (PackageNotFoundError)
        have_nav2 = False
    if mode == '2d' and not have_nav2:
        raise RuntimeError('mode:=2d 는 nav2_map_server / nav2_amcl 필요: '
                           'sudo apt install ros-jazzy-nav2-map-server ros-jazzy-nav2-amcl ros-jazzy-nav2-lifecycle-manager')
    use_map = LaunchConfiguration('use_map_server').perform(context).lower() == 'true' or mode == '2d'
    if not have_nav2:
        print('[localization] nav2_map_server 없음 -> /map 발행 생략 '
              '(sudo apt install ros-jazzy-nav2-map-server ros-jazzy-nav2-lifecycle-manager)')
    elif use_map and os.path.isfile(map_yaml):
        managed = ['map_server'] + (['amcl'] if mode == '2d' else [])
        out += [
            Node(package='nav2_map_server', executable='map_server', name='map_server',
                 parameters=[{'yaml_filename': map_yaml, 'frame_id': 'map'}, sim_time], output='screen'),
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_localization',
                 parameters=[{'autostart': True, 'node_names': managed}, sim_time]),
        ]
    out.append(Node(package='rviz2', executable='rviz2', name='rviz2',
                    arguments=['-d', os.path.join(share, 'rviz', 'localization.rviz')], parameters=[sim_time],
                    condition=IfCondition(LaunchConfiguration('use_rviz'))))
    return out


def generate_launch_description():
    share = get_package_share_directory('luco3dnav_bringup')
    passthrough = ['use_sensors', 'use_sim_time', 'wheel_odom', 'use_description', 'use_static_tf', 'imu_port']
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='3d', description='3d: map.pcd + localizer / 2d: 2D 지도 + AMCL'),
        DeclareLaunchArgument('map', default_value='', description='기준 지도 폴더 (기본: maps/nav)'),
        DeclareLaunchArgument('map_yaml', default_value='',
                              description='2D 지도 yaml (기본: <map>/grid.yaml). mode:=2d 위치 추정 + /map'),
        DeclareLaunchArgument('init_3d', default_value='true',
                              description='mode:=2d 에서 시작 위치를 3D map.pcd 로 찾아 AMCL 에 넘김'),
        DeclareLaunchArgument('use_sensors', default_value='true'),
        DeclareLaunchArgument('use_sim_time', default_value=PythonExpression(
            ["'false' if '", LaunchConfiguration('use_sensors'), "' == 'true' else 'true'"]),
                              description='bag 재생 시 true (use_sensors:=false 면 자동으로 true)'),
        DeclareLaunchArgument('wheel_odom', default_value='false'),
        DeclareLaunchArgument('use_description', default_value='true'),
        DeclareLaunchArgument('use_static_tf', default_value='true'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('use_map_server', default_value='true', description='map_yaml -> /map (2d 는 항상)'),
        DeclareLaunchArgument('imu_port', default_value='/dev/ebimu'),
        DeclareLaunchArgument('lio', default_value='true',
                              description='false: 센서 + TF + FAST-LIO 안 띄움 (localizer + global_localize 만)'),
        DeclareLaunchArgument('localizer', default_value='true',
                              description='false: mode:=3d 의 localizer + global_localize 안 띄움 (따로 켜 둔 것을 씀)'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'mapping.launch.py')),
            launch_arguments={**{k: LaunchConfiguration(k) for k in passthrough},
                              'use_pgo': 'false', 'use_rviz': 'false'}.items(),
            condition=IfCondition(LaunchConfiguration('lio'))),
        OpaqueFunction(function=nodes),
    ])
