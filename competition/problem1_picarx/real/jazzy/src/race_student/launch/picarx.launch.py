"""카메라·참가자 코드·모터 드라이버를 연결하는 실차용 최소 실행 파일입니다."""
import json
import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def setup(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    hardware = value('hardware').lower()
    if hardware not in ('true', 'false'):
        raise ValueError('hardware must be true or false')
    enabled = hardware == 'true'
    wheelbase = float(value('wheelbase') or (0.0 if enabled else .10))
    if not math.isfinite(wheelbase) or wheelbase <= 0:
        raise ValueError('wheelbase에 실측한 휠베이스(m)를 지정하세요.')
    lap_count = int(value('lap_count'))
    if lap_count <= 0:
        raise ValueError('lap_count must be positive')
    settings = json.dumps({'settings': {'id': 'arena', 'lap_count': lap_count, 'right_laps_required': 2, 'left_laps_required': 2}})
    return [
        Node(package='camera_ros', executable='camera_node', name='camera', output='screen',
             condition=IfCondition(LaunchConfiguration('camera')),
             parameters=[value('driver_config')]),
        Node(package='race_student', executable='driver', output='screen',
             parameters=[{'backend': 'picarx', 'controller': 'skeleton',
                          'course_json': ParameterValue(settings, value_type=str),
                          'vision_config': value('vision_config'), 'wheelbase': wheelbase,
                          # 실차는 power를 직접 전달하므로 속도 변환 계수를 사용하지 않습니다.
                          'speed_per_power': 1.0}]),
        Node(package='picar_lane', executable='driver_student', output='screen',
             remappings=[('/picar/drive_command', '/picar/race_command')],
             parameters=[value('driver_config'), {'hardware': enabled, 'max_power': 100.0,
                         'max_angle': 25.0, 'lane_grace': 0.0,
                         'auto_resume_on_lane_return': False}]),
    ]


def generate_launch_description():
    driver_config = Path(get_package_share_directory('picar_lane')) / 'config' / 'lane.yaml'
    return LaunchDescription([
        DeclareLaunchArgument('hardware', default_value='false'),
        DeclareLaunchArgument('camera', default_value='true'),
        DeclareLaunchArgument('wheelbase', default_value=''),
        DeclareLaunchArgument('lap_count', default_value='4'),
        DeclareLaunchArgument('vision_config', default_value=''),
        DeclareLaunchArgument('driver_config', default_value=str(driver_config)),
        OpaqueFunction(function=setup),
    ])
