import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    rnc_demo = get_package_share_directory("rnc_demo")
    simulation_launch = os.path.join(
        rnc_demo, "launch", "simulation.launch.py")
    sim_config = os.path.join(
        rnc_demo, "config", "sim_displacement_params.yaml")
    recovery_config = os.path.join(
        rnc_demo, "config", "recovery_params.yaml")

    use_sim_time = LaunchConfiguration("use_sim_time")
    use_project_rviz = LaunchConfiguration("use_project_rviz")
    use_mola_rviz = LaunchConfiguration("use_mola_rviz")
    use_mola_gui = LaunchConfiguration("use_mola_gui")
    use_gui = LaunchConfiguration("use_gui")
    enable_recovery = LaunchConfiguration("enable_recovery")
    mola_forward_odom = LaunchConfiguration("mola_forward_odom")
    sim_params = LaunchConfiguration("sim_config")
    recovery_params = LaunchConfiguration("recovery_config")

    simulation_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(simulation_launch),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "use_project_rviz": use_project_rviz,
            "use_rviz": use_mola_rviz,
            "use_mola_gui": use_mola_gui,
            "enable_recovery": enable_recovery,
            "mola_forward_odom": mola_forward_odom,
            "recovery_config": recovery_params,
        }.items(),
    )

    displacement_node = Node(
        package="rnc_demo",
        executable="sim_displacement_node",
        parameters=[
            sim_params,
            {"use_sim_time": use_sim_time},
        ],
        output="screen",
    )

    gui_node = Node(
        package="rnc_demo",
        executable="displacement_gui",
        output="screen",
        condition=IfCondition(use_gui),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_sim_time", default_value="true",
                description="Use the Gazebo clock"),
            DeclareLaunchArgument(
                "use_project_rviz", default_value="true",
                description="Open the project RViz with the MOLA local map"),
            DeclareLaunchArgument(
                "use_mola_rviz", default_value="false",
                description="Open MOLA's own RViz"),
            DeclareLaunchArgument(
                "use_mola_gui", default_value="false",
                description="Open MOLA's native GUI"),
            DeclareLaunchArgument(
                "use_gui", default_value="true",
                description="Open the Tkinter displacement window"),
            DeclareLaunchArgument(
                "enable_recovery", default_value="true",
                description="Enable displacement detection and recovery"),
            DeclareLaunchArgument(
                "mola_forward_odom", default_value="false",
                description="Feed wheel odometry from /tf to MOLA"),
            DeclareLaunchArgument(
                "sim_config", default_value=sim_config,
                description="Simulation displacement parameters"),
            DeclareLaunchArgument(
                "recovery_config", default_value=recovery_config,
                description="Recovery supervisor parameters"),
            simulation_cmd,
            displacement_node,
            gui_node,
        ]
    )
