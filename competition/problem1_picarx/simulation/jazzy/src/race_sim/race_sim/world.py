"""Generate the arena floor, black boundaries, red marker and Gazebo vehicle."""

import math
import os
import xml.etree.ElementTree as ET
from xml.sax.saxutils import escape
from .course import boundary_paths


def generate_gui(course=None, distro=None):
    """Open the whole course in view without the large default inspector panes."""
    config = """<?xml version="1.0"?>
<window><width>1200</width><height>720</height><menus><drawer default="false"/></menus><dialog_on_exit>false</dialog_on_exit></window>
<plugin filename="MinimalScene" name="3D View">
  <gz-gui><title>3D View</title><property type="bool" key="showTitleBar">false</property><property type="string" key="state">docked</property></gz-gui>
  <engine>ogre2</engine><scene>scene</scene><ambient_light>0.5 0.5 0.5</ambient_light>
  <background_color>0.18 0.22 0.28</background_color>
  <camera_pose>0 -3.3 4.1 0 0.893 1.57079632679</camera_pose>
</plugin>
<plugin filename="GzSceneManager" name="Scene Manager"><gz-gui><property key="state" type="string">floating</property><property key="width" type="double">5</property><property key="height" type="double">5</property><property key="showTitleBar" type="bool">false</property></gz-gui></plugin>
<plugin filename="InteractiveViewControl" name="Interactive view control"><gz-gui><property key="state" type="string">floating</property><property key="width" type="double">5</property><property key="height" type="double">5</property><property key="showTitleBar" type="bool">false</property></gz-gui></plugin>
<plugin filename="CameraTracking" name="Camera Tracking"><gz-gui><property key="state" type="string">floating</property><property key="width" type="double">5</property><property key="height" type="double">5</property><property key="showTitleBar" type="bool">false</property></gz-gui></plugin>
<plugin filename="WorldControl" name="World control"><gz-gui><title>World control</title><property type="bool" key="showTitleBar">false</property><property type="string" key="state">floating</property><property type="double" key="height">72</property><property type="double" key="z">1</property><anchors target="3D View"><line own="left" target="left"/><line own="bottom" target="bottom"/></anchors></gz-gui><play_pause>true</play_pause><step>true</step><start_paused>false</start_paused><use_event>true</use_event></plugin>
<plugin filename="WorldStats" name="World stats"><gz-gui><title>World stats</title><property type="bool" key="showTitleBar">false</property><property type="string" key="state">floating</property><property type="double" key="width">290</property><property type="double" key="height">110</property><anchors target="3D View"><line own="right" target="right"/><line own="bottom" target="bottom"/></anchors></gz-gui><sim_time>true</sim_time><real_time_factor>true</real_time_factor></plugin>
<plugin filename="Screenshot" name="Screenshot"><gz-gui><property key="state" type="string">floating</property><property key="x" type="double">0</property><property key="y" type="double">0</property><property key="width" type="double">50</property><property key="height" type="double">50</property><property key="showTitleBar" type="bool">false</property></gz-gui></plugin>
"""
    if _distro(distro) == "humble":
        config = config.replace("gz-gui", "ignition-gui")
    return config


def generate_world(course, distro=None):
    visuals = []

    def box(name, x, y, z, sx, sy, sz, color, yaw=0, collision=False):
        shape = f"<geometry><box><size>{sx} {sy} {sz}</size></box></geometry>"
        visuals.append(
            f'<model name="{escape(name)}"><static>true</static><pose>{x} {y} {z} 0 0 {yaw}</pose><link name="link">'
            + (f'<collision name="collision">{shape}</collision>' if collision else "")
            + f'<visual name="visual">{shape}<material><ambient>{color}</ambient><diffuse>{color}</diffuse></material></visual></link></model>'
        )

    box("ground", 0, 0, -0.05, 6, 6, 0.1, ".93 .93 .92 1", collision=True)
    for path_index, path in enumerate(boundary_paths(course)):
        for i, (a, b) in enumerate(zip(path, path[1:])):
            length = math.dist(a, b)
            if length < 1e-8:
                continue
            box(
                f"black_tape_{path_index}_{i}",
                (a[0] + b[0]) / 2,
                (a[1] + b[1]) / 2,
                0.003,
                length + 0.003,
                0.012,
                0.004,
                ".025 .025 .03 1",
                math.atan2(b[1] - a[1], b[0] - a[0]),
            )
    marker = course.get("lap_marker")
    if marker:
        red, green, blue = reversed(marker.get("bgr", (0, 0, 255)))
        color = f"{red / 255} {green / 255} {blue / 255} 1"
        box(
            "red_lap_marker",
            *marker["center"],
            0.006,
            marker["length"],
            marker["width"],
            0.002,
            color,
            marker.get("yaw", 0.0),
        )
    sx, sy, yaw = course["start"]
    wheels = []
    for side, y in [("left", 0.20), ("right", -0.20)]:
        wheels.append(f'''
        <link name="{side}_wheel"><pose>0.05 {y} .10 1.57079632679 0 0</pose>
          <inertial><mass>.15</mass><inertia><ixx>.0004</ixx><iyy>.0004</iyy><izz>.00075</izz></inertia></inertial>
          <collision name="collision"><geometry><cylinder><radius>.10</radius><length>.045</length></cylinder></geometry></collision>
          <visual name="visual"><geometry><cylinder><radius>.10</radius><length>.045</length></cylinder></geometry><material><diffuse>.1 .1 .12 1</diffuse></material></visual>
        </link>
        <joint name="{side}_joint" type="revolute"><parent>base_link</parent><child>{side}_wheel</child>
          <axis><xyz expressed_in="__model__">0 1 0</xyz><limit><lower>-1e16</lower><upper>1e16</upper></limit></axis>
        </joint>''')
    sdf = f"""<?xml version="1.0"?>
<sdf version="1.9"><world name="first_lap">
  <physics name="physics" type="ignored"><max_step_size>.005</max_step_size><real_time_factor>1</real_time_factor></physics>
  <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
  <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
  <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
  <gravity>0 0 -9.81</gravity>
  <light name="sun" type="directional"><pose>0 0 10 0 0 0</pose><diffuse>.9 .9 .9 1</diffuse><direction>-.3 -.4 -1</direction></light>
  {"".join(visuals)}
  <model name="student_car"><pose>{sx} {sy} 0 0 0 {yaw}</pose>
    <link name="base_link"><pose>0 0 .20 0 0 0</pose>
      <inertial><mass>2</mass><inertia><ixx>.025</ixx><iyy>.04</iyy><izz>.05</izz></inertia></inertial>
      <collision name="collision"><geometry><box><size>.45 .30 .12</size></box></geometry></collision>
      <visual name="visual"><geometry><box><size>.45 .30 .12</size></box></geometry><material><diffuse>.2 .85 .65 1</diffuse></material></visual>
    </link>
    {"".join(wheels)}
    <link name="caster"><pose>-.17 0 .045 0 0 0</pose><inertial><mass>.05</mass><inertia><ixx>.00004</ixx><iyy>.00004</iyy><izz>.00004</izz></inertia></inertial>
      <collision name="collision"><geometry><sphere><radius>.045</radius></sphere></geometry><surface><friction><ode><mu>0</mu><mu2>0</mu2></ode></friction></surface></collision>
      <visual name="visual"><geometry><sphere><radius>.045</radius></sphere></geometry></visual>
    </link>
    <joint name="caster_fixed" type="fixed"><parent>base_link</parent><child>caster</child></joint>
    <plugin filename="gz-sim-diff-drive-system" name="gz::sim::systems::DiffDrive">
      <left_joint>left_joint</left_joint><right_joint>right_joint</right_joint><wheel_separation>.4</wheel_separation><wheel_radius>.1</wheel_radius>
      <topic>/race/internal/cmd_vel</topic><odom_topic>/race/internal/wheel_odometry</odom_topic>
      <max_linear_acceleration>2</max_linear_acceleration><min_linear_acceleration>-3</min_linear_acceleration>
      <max_angular_acceleration>4</max_angular_acceleration><min_angular_acceleration>-4</min_angular_acceleration>
    </plugin>
    <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
      <odom_topic>/race/internal/odometry</odom_topic><odom_frame>map</odom_frame><robot_base_frame>base_link</robot_base_frame>
      <dimensions>2</dimensions><odom_publish_frequency>40</odom_publish_frequency>
    </plugin>
  </model>
</world></sdf>"""
    scale = course.get("vehicle_scale", 1.0)
    if scale != 1.0:
        root = ET.fromstring(sdf)
        car = root.find("world/model[@name='student_car']")
        for link in car.findall("link"):
            pose = link.find("pose")
            values = [float(v) for v in pose.text.split()]
            pose.text = " ".join(
                str(v * scale if i < 3 else v) for i, v in enumerate(values)
            )
        for element in car.findall(".//geometry/box/size"):
            element.text = " ".join(str(float(v) * scale) for v in element.text.split())
        for query in (
            ".//geometry/cylinder/radius",
            ".//geometry/cylinder/length",
            ".//geometry/sphere/radius",
        ):
            for element in car.findall(query):
                element.text = str(float(element.text) * scale)
        for element in car.findall(".//inertia/*"):
            element.text = str(float(element.text) * scale * scale)
        drive = car.find("plugin[@name='gz::sim::systems::DiffDrive']")
        for key in (
            "wheel_separation",
            "wheel_radius",
            "max_linear_acceleration",
            "min_linear_acceleration",
        ):
            drive.find(key).text = str(float(drive.find(key).text) * scale)
        sdf = ET.tostring(root, encoding="unicode")
    if _distro(distro) == "humble":
        sdf = sdf.replace('version="1.9"', 'version="1.8"')
        sdf = sdf.replace("gz-sim-", "ignition-gazebo-")
        sdf = sdf.replace("gz::sim::", "ignition::gazebo::")
    return sdf


def _distro(value):
    value = value or os.environ.get("ROS_DISTRO", "jazzy")
    if value not in ("humble", "jazzy"):
        raise ValueError("Use ROS 2 Humble or Jazzy")
    return value
