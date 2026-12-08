import os
import subprocess
from glob import glob
from setuptools import find_packages, setup

package_name = 'tb3_smc_tracker'


def ensure_rf2o_cloned():
    """Automatically clone rf2o_laser_odometry (ros2 branch) into workspace src/ if missing."""
    check = subprocess.run(
        ['ros2', 'pkg', 'prefix', 'rf2o_laser_odometry'],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL
    )
    if check.returncode == 0:
        return

    pkg_dir = os.path.dirname(os.path.abspath(__file__))
    src_dir = os.path.dirname(pkg_dir)
    rf2o_dir = os.path.join(src_dir, 'rf2o_laser_odometry')

    if os.path.basename(src_dir) == 'src' and not os.path.exists(rf2o_dir):
        print('[tb3_smc_tracker] rf2o_laser_odometry not found. Cloning from GitHub...')
        subprocess.run(
            [
                'git', 'clone', '--branch', 'ros2',
                'https://github.com/MAPIRlab/rf2o_laser_odometry.git',
                rf2o_dir
            ],
            check=False
        )


ensure_rf2o_cloned()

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
    description='SMC trajectory tracking with rf2o and EKF for TurtleBot3 Burger',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'smc_controller = tb3_smc_tracker.smc_controller:main',
            'trajectory_visualizer = tb3_smc_tracker.trajectory_visualizer:main',
        ],
    },
)