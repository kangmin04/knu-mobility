from glob import glob
from setuptools import setup

setup(
    name="race_sim",
    version="0.1.0",
    packages=["race_sim"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/race_sim"]),
        ("share/race_sim", ["package.xml"]),
        ("share/race_sim/config", glob("config/*.json")),
        ("share/race_sim/launch", glob("launch/*.launch.py")),
    ],
    package_data={"race_sim": ["dashboard.html"]},
    install_requires=["setuptools"],
    zip_safe=False,
    maintainer="Race organizers",
    maintainer_email="organizer@example.com",
    description="Beginner 2D/Gazebo driving race",
    license="MIT",
    entry_points={"console_scripts": ["simulator = race_sim.sim_node:main"]},
)
