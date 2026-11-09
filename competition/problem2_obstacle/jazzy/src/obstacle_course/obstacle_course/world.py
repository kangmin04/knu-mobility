"""Gazebo course with native LiDAR, ideal provided odometry and contact sensors."""
import xml.etree.ElementTree as ET

from .layout import center, edges, walls


def generate_world(layout, boxes, distro):
    root = ET.Element('sdf', version='1.8' if distro == 'humble' else '1.9')
    world = ET.SubElement(root, 'world', name='obstacle_course')
    physics = ET.SubElement(world, 'physics', name='physics', type='ignored')
    ET.SubElement(physics, 'max_step_size').text = '.005'
    ET.SubElement(physics, 'real_time_factor').text = '1'
    ET.SubElement(world, 'gravity').text = '0 0 -9.81'
    for filename, name in (('physics', 'Physics'), ('user-commands', 'UserCommands'),
                           ('scene-broadcaster', 'SceneBroadcaster'), ('sensors', 'Sensors'),
                           ('contact', 'Contact')):
        plugin = ET.SubElement(world, 'plugin', filename=f'gz-sim-{filename}-system',
                               name=f'gz::sim::systems::{name}')
        if name == 'Sensors':
            ET.SubElement(plugin, 'render_engine').text = 'ogre2'
    light = ET.SubElement(world, 'light', name='sun', type='directional')
    ET.SubElement(light, 'pose').text = '0 0 10 0 0 0'
    ET.SubElement(light, 'diffuse').text = '.9 .9 .9 1'
    ET.SubElement(light, 'direction').text = '-.3 -.4 -1'

    def box(name, x, y, width, depth, height, color, contact=True, z=None):
        model = ET.SubElement(world, 'model', name=name)
        ET.SubElement(model, 'static').text = 'true'
        ET.SubElement(model, 'pose').text = f'{x} {y} {height/2 if z is None else z} 0 0 0'
        link = ET.SubElement(model, 'link', name='body')
        for kind in ('collision', 'visual'):
            part = ET.SubElement(link, kind, name=kind)
            ET.SubElement(ET.SubElement(ET.SubElement(part, 'geometry'), 'box'), 'size').text = f'{width} {depth} {height}'
            if kind == 'visual':
                material = ET.SubElement(part, 'material')
                ET.SubElement(material, 'ambient').text = color
                ET.SubElement(material, 'diffuse').text = color
        if contact:
            sensor = ET.SubElement(link, 'sensor', name='contact', type='contact')
            ET.SubElement(sensor, 'always_on').text = 'true'
            ET.SubElement(sensor, 'update_rate').text = '20'
            contact_settings = ET.SubElement(sensor, 'contact')
            ET.SubElement(contact_settings, 'collision').text = 'collision'
            ET.SubElement(contact_settings, 'topic').text = '/obstacle/internal/contacts'

    extent = layout['size']*layout['cell_m']
    box('ground', extent/2, extent/2, extent+12, extent+12, .1, '.92 .92 .90 1', False, -.05)
    for name, (ax, ay), (bx, by) in walls(layout['size'], edges(layout)):
        box(name, (ax+bx)*layout['cell_m']/2, (ay+by)*layout['cell_m']/2,
            (bx-ax)*layout['cell_m']+.12, (by-ay)*layout['cell_m']+.12, .52, '.28 .40 .56 1')
    for index, (x, y, width, depth) in enumerate(boxes):
        box(f'unknown_box_{index}', x, y, width, depth, .52, '.95 .43 .12 1')
    goal_x, goal_y = center(layout['goal'], layout['cell_m'])
    box('goal', goal_x, goal_y, .35, .35, .008, '.15 .8 .4 1', False)
    x, y = center(layout['start'], layout['cell_m'])
    robot = ET.fromstring(f'''
    <model name="obstacle_robot"><pose>{x} {y} 0 0 0 0</pose>
      <link name="base_link"><pose>0 0 .13 0 0 0</pose>
        <inertial><mass>2</mass><inertia><ixx>.015</ixx><iyy>.02</iyy><izz>.025</izz></inertia></inertial>
        <collision name="body"><geometry><box><size>.30 .22 .10</size></box></geometry></collision>
        <visual name="body"><geometry><box><size>.30 .22 .10</size></box></geometry><material><diffuse>.1 .8 .6 1</diffuse></material></visual>
        <sensor name="lidar" type="gpu_lidar"><pose>0 0 .15 0 0 0</pose>
          <topic>/scan</topic><update_rate>10</update_rate><always_on>true</always_on><visualize>true</visualize>
          <lidar><scan><horizontal><samples>360</samples><resolution>1</resolution><min_angle>-3.14159265</min_angle><max_angle>3.14159265</max_angle></horizontal></scan>
            <range><min>.08</min><max>8</max><resolution>.01</resolution></range>
          </lidar>
        </sensor>
      </link>
      <link name="caster"><pose>-.12 0 .025 0 0 0</pose>
        <inertial><mass>.05</mass><inertia><ixx>.00001</ixx><iyy>.00001</iyy><izz>.00001</izz></inertia></inertial>
        <collision name="collision"><geometry><sphere><radius>.025</radius></sphere></geometry><surface><friction><ode><mu>0</mu><mu2>0</mu2></ode></friction></surface></collision>
        <visual name="visual"><geometry><sphere><radius>.025</radius></sphere></geometry></visual>
      </link>
      <joint name="caster_fixed" type="fixed"><parent>base_link</parent><child>caster</child></joint>
      <plugin filename="gz-sim-diff-drive-system" name="gz::sim::systems::DiffDrive">
        <left_joint>left_joint</left_joint><right_joint>right_joint</right_joint><wheel_separation>.32</wheel_separation><wheel_radius>.06</wheel_radius>
        <topic>/cmd_vel</topic><odom_topic>/obstacle/internal/wheel_odometry</odom_topic><frame_id>odom</frame_id><child_frame_id>base_link</child_frame_id><odom_publish_frequency>30</odom_publish_frequency>
        <max_linear_acceleration>.8</max_linear_acceleration><min_linear_acceleration>-1.2</min_linear_acceleration>
        <max_angular_acceleration>3</max_angular_acceleration><min_angular_acceleration>-3</min_angular_acceleration>
      </plugin>
      <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
        <odom_topic>/odom</odom_topic><odom_frame>map</odom_frame><robot_base_frame>base_link</robot_base_frame><dimensions>2</dimensions><odom_publish_frequency>30</odom_publish_frequency>
      </plugin>
    </model>''')
    for side, wheel_y in (('left', .16), ('right', -.16)):
        robot.append(ET.fromstring(f'''
        <link name="{side}_wheel"><pose>.04 {wheel_y} .06 1.57079632679 0 0</pose>
          <inertial><mass>.1</mass><inertia><ixx>.0001</ixx><iyy>.0001</iyy><izz>.00018</izz></inertia></inertial>
          <collision name="collision"><geometry><cylinder><radius>.06</radius><length>.035</length></cylinder></geometry></collision>
          <visual name="visual"><geometry><cylinder><radius>.06</radius><length>.035</length></cylinder></geometry><material><diffuse>.12 .12 .14 1</diffuse></material></visual>
        </link>'''))
        robot.append(ET.fromstring(f'''
        <joint name="{side}_joint" type="revolute"><parent>base_link</parent><child>{side}_wheel</child>
          <axis><xyz expressed_in="__model__">0 1 0</xyz><limit><lower>-1e16</lower><upper>1e16</upper></limit></axis>
        </joint>'''))
    world.append(robot)
    text = ET.tostring(root, encoding='unicode')
    if distro == 'humble':
        text = text.replace('gz-sim-', 'ignition-gazebo-').replace('gz::sim::', 'ignition::gazebo::')
    return text


def generate_gui(layout, distro):
    extent = layout['size']*layout['cell_m']
    tag = 'ignition-gui' if distro == 'humble' else 'gz-gui'
    return f'''<?xml version="1.0"?>
<window><width>1280</width><height>800</height><dialog_on_exit>false</dialog_on_exit></window>
<plugin filename="MinimalScene" name="3D View"><{tag}><title>3D View</title><property key="state" type="string">docked</property></{tag}>
<engine>ogre2</engine><scene>scene</scene><ambient_light>.6 .6 .6</ambient_light><background_color>.2 .24 .28</background_color>
<camera_pose>{extent/2} {-extent*.35} {extent*1.1} 0 .9 1.57079632679</camera_pose></plugin>
<plugin filename="GzSceneManager" name="Scene Manager"><{tag}><property key="state" type="string">floating</property><property key="width" type="double">5</property><property key="height" type="double">5</property></{tag}></plugin>
<plugin filename="InteractiveViewControl" name="View control"><{tag}><property key="state" type="string">floating</property><property key="width" type="double">5</property><property key="height" type="double">5</property></{tag}></plugin>
<plugin filename="WorldControl" name="World control"><{tag}><property key="state" type="string">floating</property></{tag}><play_pause>true</play_pause><start_paused>false</start_paused><use_event>true</use_event></plugin>'''
