"""Gazebo-only obstacle course with native sensors and student/reference nodes."""
import json
import os
from pathlib import Path
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from obstacle_course.scenarios import CASES, obstacles
from obstacle_course.world import generate_gui, generate_world


def setup(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    distro = os.environ.get('ROS_DISTRO', 'jazzy')
    if distro not in ('humble', 'jazzy'):
        raise ValueError('Use ROS 2 Humble or Jazzy')
    case, mode = value('case'), value('mode')
    if case not in CASES or mode != 'student':
        raise ValueError(f'case must be one of {CASES}; mode must be student')
    map_path = str(Path(value('map_path')).resolve())
    layout = json.loads(Path(map_path).read_text(encoding='utf-8'))
    boxes = obstacles(layout, case, value('scenario_path'))
    directory = Path(tempfile.mkdtemp(prefix='obstacle_course_'))
    world = directory/'course.sdf'
    world.write_text(generate_world(layout, boxes, distro), encoding='utf-8')
    command = ['ign', 'gazebo'] if distro == 'humble' else ['gz', 'sim']
    command += ['-r', '-v', '2']
    if value('gui').lower() == 'true':
        gui = directory/'gui.config'
        gui.write_text(generate_gui(layout, distro), encoding='utf-8')
        command += ['--gui-config', str(gui)]
    else:
        command += ['-s', '--headless-rendering']
    messages = 'ignition.msgs' if distro == 'humble' else 'gz.msgs'
    bridges = [f'/clock@rosgraph_msgs/msg/Clock[{messages}.Clock',
               f'/scan@sensor_msgs/msg/LaserScan[{messages}.LaserScan',
               f'/odom@nav_msgs/msg/Odometry[{messages}.Odometry',
               f'/cmd_vel@geometry_msgs/msg/Twist]{messages}.Twist',
               f'/obstacle/internal/contacts@ros_gz_interfaces/msg/Contacts[{messages}.Contacts']
    actions = [ExecuteProcess(cmd=command+[str(world)], output='screen'),
               Node(package='ros_gz_bridge', executable='parameter_bridge', name='obstacle_bridge',
                    arguments=bridges, output='screen')]
    for role in ('perception', 'planner', 'controller'):
        actions.append(Node(package='obstacle_course', executable=role, output='screen',
                            parameters=[{'use_sim_time': True, 'map_path': map_path, 'mode': mode}]))
    actions += [Node(package='obstacle_course', executable='safety', output='screen', parameters=[{'use_sim_time': True}]),
                Node(package='obstacle_course', executable='judge', output='screen',
                     parameters=[{'use_sim_time': True, 'map_path': map_path, 'case': case,
                                  'boxes_json': json.dumps(boxes), 'result_path': value('result_path'),
                                  'time_limit': float(value('time_limit'))}])]
    return actions


def generate_launch_description():
    default_map = Path(get_package_share_directory('obstacle_course'))/'config/map.json'
    defaults = dict(map_path=str(default_map), case='partial-left', mode='student', gui='true',
                    scenario_path='', result_path='output/result.json', time_limit='240')
    return LaunchDescription([DeclareLaunchArgument(name, default_value=default) for name, default in defaults.items()]
                             + [OpaqueFunction(function=setup)])
