"""Launch the Gazebo arena and its camera-only participant controller."""

import os
from pathlib import Path
import tempfile
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from race_sim.course import load_course
from race_sim.world import generate_gui, generate_world


def setup(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    if value("backend") != "gazebo":
        raise ValueError("This package requires backend:=gazebo")
    controller = value("controller")
    if controller not in ("skeleton", "example", "none"):
        raise ValueError("controller must be skeleton, example or none")
    distro = os.environ.get("ROS_DISTRO", "jazzy")
    if distro not in ("humble", "jazzy"):
        raise ValueError("Use ROS 2 Humble or Jazzy")
    course_path = value("course_path") or value("course")
    course = load_course(course_path)
    directory = Path(tempfile.mkdtemp(prefix="arena_world_"))
    world = directory / "arena.sdf"
    world.write_text(generate_world(course, distro), encoding="utf-8")
    command = ["ign", "gazebo"] if distro == "humble" else ["gz", "sim"]
    command += ["-r", "-v", "2"]
    if value("gui").lower() == "true":
        gui = directory / "gui.config"
        gui.write_text(generate_gui(course, distro), encoding="utf-8")
        command += ["--gui-config", str(gui)]
    else:
        command += ["-s"]
    messages = "ignition.msgs" if distro == "humble" else "gz.msgs"
    actions = [
        ExecuteProcess(cmd=command + [str(world)], output="screen"),
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            name="race_bridge",
            output="screen",
            arguments=[
                f"/clock@rosgraph_msgs/msg/Clock[{messages}.Clock",
                f"/race/internal/odometry@nav_msgs/msg/Odometry[{messages}.Odometry",
                f"/race/internal/cmd_vel@geometry_msgs/msg/Twist]{messages}.Twist",
            ],
        ),
        Node(
            package="race_sim",
            executable="simulator",
            output="screen",
            parameters=[
                dict(
                    backend="gazebo",
                    port=int(value("port")),
                    result_path=value("result_path"),
                    course_path=course_path,
                    use_sim_time=True,
                )
            ],
        ),
    ]
    if controller != "none":
        actions.append(
            Node(
                package="race_student",
                executable="driver",
                name="race_student",
                output="screen",
                parameters=[
                    dict(
                        controller=controller,
                        use_sim_time=True,
                        vision_only=True,
                        vision_config=value("vision_config"),
                    )
                ],
            )
        )
    return actions


def generate_launch_description():
    defaults = dict(
        backend="gazebo",
        controller="skeleton",
        gui="true",
        port="8090",
        result_path="output/result.json",
        course_path="",
        course="arena",
        vision_config="",
    )
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]
        + [OpaqueFunction(function=setup)]
    )
