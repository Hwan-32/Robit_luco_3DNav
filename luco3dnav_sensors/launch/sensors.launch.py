"""EBIMU(/imu/data) + Velodyne VLP-16(/velodyne_points) + LED(아두이노, led_node.py 설명)."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('luco3dnav_sensors')
    ebimu_cfg = os.path.join(share, 'config', 'ebimu.yaml')
    velo_cfg = os.path.join(share, 'config', 'velodyne.yaml')
    velo_calib = os.path.join(
        get_package_share_directory('velodyne_pointcloud'), 'params', 'VLP16db.yaml')

    use_imu = LaunchConfiguration('use_imu')
    use_lidar = LaunchConfiguration('use_lidar')
    imu_port = LaunchConfiguration('imu_port')
    use_led = LaunchConfiguration('use_led')

    return LaunchDescription([
        DeclareLaunchArgument('use_imu', default_value='true'),
        DeclareLaunchArgument('use_lidar', default_value='true'),
        DeclareLaunchArgument('imu_port', default_value='/dev/ebimu'),  # udev 링크. ttyUSB 번호는 재부팅마다 바뀜
        DeclareLaunchArgument('use_led', default_value='true'),  # 아두이노 없으면 2초마다 다시 찾기만 함

        Node(package='luco3dnav_sensors', executable='ebimu_imu_node', name='ebimu_imu_node',
             parameters=[ebimu_cfg, {'port': imu_port}], output='screen',
             condition=IfCondition(use_imu)),

        Node(package='velodyne_driver', executable='velodyne_driver_node',
             name='velodyne_driver_node', parameters=[velo_cfg], output='screen',
             condition=IfCondition(use_lidar)),
        Node(package='velodyne_pointcloud', executable='velodyne_transform_node',
             name='velodyne_transform_node', parameters=[velo_cfg, {'calibration': velo_calib}],
             output='screen', condition=IfCondition(use_lidar)),

        Node(package='luco3dnav_sensors', executable='led_node', name='led_node', output='screen',
             condition=IfCondition(use_led)),
    ])
