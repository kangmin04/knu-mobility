from glob import glob
from setuptools import find_packages, setup

setup(
    name='obstacle_course', version='0.1.0', packages=find_packages(),
    data_files=[('share/ament_index/resource_index/packages', ['resource/obstacle_course']),
                ('share/obstacle_course', ['package.xml']),
                ('share/obstacle_course/config', glob('config/*.json')),
                ('share/obstacle_course/launch', glob('launch/*.launch.py'))],
    install_requires=['setuptools'], zip_safe=False,
    entry_points={'console_scripts': [
        'perception = obstacle_course.nodes:perception_main',
        'planner = obstacle_course.nodes:planner_main',
        'controller = obstacle_course.nodes:controller_main',
        'safety = obstacle_course.safety:main',
        'judge = obstacle_course.judge:main',
    ]},
)
