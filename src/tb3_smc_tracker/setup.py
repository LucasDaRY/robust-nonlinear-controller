import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'tb3_smc_tracker'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.world')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Robotics Team',
    maintainer_email='dev@robotics.local',
    description='Suivi de trajectoire robuste SMC avec rf2o et EKF pour TurtleBot3 Burger',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'smc_controller = tb3_smc_tracker.smc_controller:main',
            'trajectory_visualizer = tb3_smc_tracker.trajectory_visualizer:main',
        ],
    },
)