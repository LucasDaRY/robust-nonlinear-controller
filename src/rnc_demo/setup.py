import os
from glob import glob
from setuptools import find_packages, setup

package_name = "rnc_demo"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (
            "share/" + package_name + "/launch",
            [
                "launch/talker_listener.launch.py",
                "launch/simulation.launch.py",
                "launch/drawn_trajectory_simulation.launch.py",
                "launch/real_robot.launch.py",
                "launch/mola_slam.launch.py",
                "launch/displacement_test.launch.py",
            ],
        ),
        ("share/" + package_name + "/worlds", ["worlds/custom_room.world"]),
        ("share/" + package_name + "/worlds", ["worlds/empty_world.world"]),
        # ("share/" + package_name + "/config", ["config/ekf.yaml"]),
        (
            "share/" + package_name + "/config",
            [
                "config/smc_params.yaml",
                "config/mola_lidar2d_points.yaml",
                "config/sim_displacement_params.yaml",
                "config/recovery_params.yaml",
                "config/recovery_mola_params.yaml",
            ],
        ),
        ("share/" + package_name + "/rviz", ["rviz/trajectory.rviz"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Lucas David",
    maintainer_email="lucas@lucas-david-ry.com",
    description="Publisher and subscriber on a plain std_msgs/String topic.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "talker = rnc_demo.talker:main",
            "listener = rnc_demo.listener:main",
            "odom_node = rnc_demo.odom_node:main",
            "trajectory_node = rnc_demo.trajectory_node:main",
            "smc_node = rnc_demo.smc_node:main",
            "sim_displacement_node = rnc_demo.sim_displacement_node:main",
            "recovery_supervisor = rnc_demo.recovery_supervisor:main",
            "displacement_gui = rnc_demo.displacement_gui:main",
        ],
    },
)