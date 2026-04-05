from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'dynamic_obstacles'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='noirphantom',
    maintainer_email='asw3924@gmail.com',
    description='Dynamic obstacle Gazebo environment',
    license='MIT',

    data_files=[
        # REQUIRED for ROS 2
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),

        ('share/' + package_name, ['package.xml']),

        # Launch files
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')),

        # World files
        (os.path.join('share', package_name, 'worlds'),
            glob('worlds/*.world')),
    ],

    entry_points={
        'console_scripts': [
            'obstacle_spawner = dynamic_obstacles.obstacle_spawner:main',
            'obstacle_mover = dynamic_obstacles.obstacle_mover:main',
        ],
    },
)