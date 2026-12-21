"""로봇 카메라 2대 (RealSense D435, 기본 컬러만). 로봇 PC에서 실행.

depth:=true : 깊이도 켜고 컬러에 정렬 (.../aligned_depth_to_color/image_raw). 3D Nav VICTIM 단계(victim_detector)에 필요.

손목: /camera/camera/color/image_raw (lucoCV 기본 토픽)
헤드: /head/camera/color/image_raw

두 대 모두 USB 3로 연결할 것 (로그의 'Device USB type'이 3.x).
원격에서는 압축 토픽(.../image_raw/compressed)만 구독할 것.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

JPEG_QUALITY = 80   # 기본 95보다 용량이 절반 이하 (와이파이 부담을 줄임)


def camera(arg, namespace):
    return Node(
        package='realsense2_camera', executable='realsense2_camera_node',
        namespace=namespace, name='camera', output='screen',
        condition=IfCondition(LaunchConfiguration(arg)),
        parameters=[{
            'camera_name': f'{arg}_camera' if namespace != 'camera' else 'camera',
            'serial_no': ParameterValue(LaunchConfiguration(f'{arg}_serial'), value_type=str),
            'enable_color': True,
            'enable_depth': ParameterValue(LaunchConfiguration('depth'), value_type=bool),
            'align_depth.enable': ParameterValue(LaunchConfiguration('depth'), value_type=bool),
            'depth_module.depth_profile': '640x480x15',
            'enable_infra1': False,
            'enable_infra2': False,
            'rgb_camera.color_profile': '640x480x15',
            '.camera.color.image_raw.compressed.jpeg_quality': JPEG_QUALITY,
        }])


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('wrist', default_value='true', description='손목 카메라 켜기'),
        DeclareLaunchArgument('head', default_value='true', description='헤드 카메라 켜기'),
        DeclareLaunchArgument('depth', default_value='false', description='true: 깊이 + 컬러 정렬 (victim box 검출용)'),
        DeclareLaunchArgument('wrist_serial', default_value='233522070302'),
        DeclareLaunchArgument('head_serial', default_value='233522070244'),
        camera('wrist', 'camera'),
        camera('head', 'head'),
    ])
