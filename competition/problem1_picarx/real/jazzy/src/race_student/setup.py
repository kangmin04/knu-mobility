from glob import glob
from setuptools import setup

setup(name='race_student', version='0.1.0', packages=['race_student'],
      data_files=[('share/ament_index/resource_index/packages', ['resource/race_student']),
                  ('share/race_student', ['package.xml']),
                  ('share/race_student/launch', glob('launch/*.launch.py'))],
      install_requires=['setuptools'], zip_safe=False,
      package_data={'race_student': ['figure_eight.json']},
      maintainer='Race organizers', maintainer_email='organizer@example.com',
      description='Participant ROS 2 driving skeleton', license='MIT',
      entry_points={'console_scripts': ['driver = race_student.node:main']})
