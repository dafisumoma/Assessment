"""
Package setup for greenhouse_nav -- ROS 2 ament_python build.

Installs the mission node executable (``greenhouse_mission``) and data
files: launch files, YAML configs, static map, and Gazebo world.
"""

from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'greenhouse_nav'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob(os.path.join('launch', '*.launch.py'))),
        (os.path.join('share', package_name, 'config'),
            glob(os.path.join('config', '*.yaml'))),
        (os.path.join('share', package_name, 'maps'),
            glob(os.path.join('maps', '*.yaml')) +
            glob(os.path.join('maps', '*.pgm'))),
        (os.path.join('share', package_name, 'worlds'),
            glob(os.path.join('worlds', '*.sdf'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ironman',
    maintainer_email='daniel.m.martins@inesctec.pt',
    description=(
        'Greenhouse navigation assessment package for TurtleBot3, Nav2, '
        'and Gazebo simulation.'
    ),
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'greenhouse_mission = greenhouse_nav.mission_node:main',
        ],
    },
)
