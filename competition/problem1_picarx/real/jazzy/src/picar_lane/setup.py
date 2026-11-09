from glob import glob
from setuptools import setup

setup(name='picar_lane', version='0.1.0', packages=['picar_lane'],
      data_files=[('share/ament_index/resource_index/packages', ['resource/picar_lane']),
                  ('share/picar_lane', ['package.xml']),
                  ('share/picar_lane/config', glob('config/*.yaml'))],
      install_requires=['setuptools'], zip_safe=True,
      entry_points={'console_scripts': ['driver_student = picar_lane.driver_student:main']})
