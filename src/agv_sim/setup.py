from setuptools import find_packages, setup
import os
from glob import glob


package_name = 'agv_sim'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
                (os.path.join('share', package_name, 'launch'),
            glob('launch/*.py')),

        (os.path.join('share', package_name, 'worlds'),
            glob('worlds/*.world')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='nayaah',
    maintainer_email='nayaah@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'generate_world = agv_sim.generate_world:main',
            'ga_planner = agv_sim.ga_planner:main',
            'waypoint_follower = agv_sim.waypoint_follower:main',
            'trajectory_logger = agv_sim.trajectory_logger:main',
        ],
    },
)
